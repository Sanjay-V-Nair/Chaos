#include "media/video_decoder.h"

#include "core/log.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/display.h>
#include <libavutil/hwcontext.h>
#include <libavutil/imgutils.h>
#include <libswscale/swscale.h>
}

#include <cmath>

namespace chaos {
namespace {

std::string av_message(int err) {
  char buf[AV_ERROR_MAX_STRING_SIZE] = {};
  av_strerror(err, buf, sizeof(buf));
  return buf;
}

std::unexpected<Error> io_fail(const std::filesystem::path& path, std::string what, int err) {
  return std::unexpected(make_error(Errc::io, what + " '" + path.string() + "': " + av_message(err)));
}

// Display-matrix rotation as the clockwise angle needed to show the frame upright.
int stream_rotation(const AVStream* st) {
  const AVPacketSideData* sd = av_packet_side_data_get(st->codecpar->coded_side_data, st->codecpar->nb_coded_side_data,
                                                      AV_PKT_DATA_DISPLAYMATRIX);
  if (!sd || sd->size < 9 * sizeof(int32_t)) return 0;
  const double ccw = av_display_rotation_get(reinterpret_cast<const int32_t*>(sd->data));
  if (std::isnan(ccw)) return 0;
  int cw = static_cast<int>(std::lround(-ccw / 90.0)) * 90;
  return ((cw % 360) + 360) % 360;
}

AVPixelFormat pick_format(AVCodecContext*, const AVPixelFormat* formats) {
  for (const AVPixelFormat* f = formats; *f != AV_PIX_FMT_NONE; ++f)
    if (*f == AV_PIX_FMT_VIDEOTOOLBOX) return *f;
  return formats[0];  // software format; decoder falls back
}

// Rotates a tightly packed RGB24 image clockwise by 90, 180 or 270 degrees.
std::vector<std::uint8_t> rotate_rgb(const std::vector<std::uint8_t>& src, int w, int h, int deg) {
  std::vector<std::uint8_t> dst(src.size());
  const int dw = deg == 180 ? w : h;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      int dx = 0, dy = 0;
      if (deg == 90) {
        dx = h - 1 - y;
        dy = x;
      } else if (deg == 180) {
        dx = w - 1 - x;
        dy = h - 1 - y;
      } else {  // 270
        dx = y;
        dy = w - 1 - x;
      }
      const std::uint8_t* s = &src[(static_cast<size_t>(y) * w + x) * 3];
      std::uint8_t* d = &dst[(static_cast<size_t>(dy) * dw + dx) * 3];
      d[0] = s[0];
      d[1] = s[1];
      d[2] = s[2];
    }
  }
  return dst;
}

}  // namespace

struct VideoDecoder::Impl {
  std::filesystem::path path;
  AVFormatContext* fmt = nullptr;
  AVCodecContext* codec = nullptr;
  AVBufferRef* hw_device = nullptr;
  SwsContext* sws = nullptr;
  AVPacket* packet = av_packet_alloc();
  AVFrame* frame = av_frame_alloc();
  AVFrame* sw_frame = av_frame_alloc();
  int stream = -1;
  AVRational time_base{1, 1};
  double frame_step_s = 1.0 / 30.0;
  bool sent_flush = false;
  bool have_origin = false;
  double origin_s = 0;
  double last_time_s = 0;

  ~Impl() {
    sws_freeContext(sws);
    av_frame_free(&sw_frame);
    av_frame_free(&frame);
    av_packet_free(&packet);
    avcodec_free_context(&codec);
    av_buffer_unref(&hw_device);
    avformat_close_input(&fmt);
  }
};

VideoDecoder::~VideoDecoder() = default;

Result<std::unique_ptr<VideoDecoder>> VideoDecoder::open(const std::filesystem::path& path, DecodeOptions opt) {
  std::unique_ptr<VideoDecoder> dec(new VideoDecoder());
  dec->impl_ = std::make_unique<Impl>();
  Impl& m = *dec->impl_;
  m.path = path;
  if (!m.packet || !m.frame || !m.sw_frame) return std::unexpected(make_error(Errc::io, "out of memory"));

  if (int r = avformat_open_input(&m.fmt, path.c_str(), nullptr, nullptr); r < 0) return io_fail(path, "cannot open", r);
  if (int r = avformat_find_stream_info(m.fmt, nullptr); r < 0) return io_fail(path, "cannot read streams of", r);
  const AVCodec* codec = nullptr;
  m.stream = av_find_best_stream(m.fmt, AVMEDIA_TYPE_VIDEO, -1, -1, &codec, 0);
  if (m.stream < 0 || !codec) return io_fail(path, "no decodable video stream in", m.stream < 0 ? m.stream : AVERROR_DECODER_NOT_FOUND);
  AVStream* st = m.fmt->streams[m.stream];
  m.time_base = st->time_base;
  if (st->avg_frame_rate.num > 0 && st->avg_frame_rate.den > 0) m.frame_step_s = 1.0 / av_q2d(st->avg_frame_rate);

  m.codec = avcodec_alloc_context3(codec);
  if (!m.codec) return std::unexpected(make_error(Errc::io, "out of memory"));
  if (int r = avcodec_parameters_to_context(m.codec, st->codecpar); r < 0) return io_fail(path, "bad codec parameters in", r);
  // A concealed, damaged frame would feed garbage joints downstream; a gap is filled cleanly later.
  m.codec->err_recognition |= AV_EF_EXPLODE;
  if (opt.hardware) {
    if (av_hwdevice_ctx_create(&m.hw_device, AV_HWDEVICE_TYPE_VIDEOTOOLBOX, nullptr, nullptr, 0) == 0) {
      m.codec->hw_device_ctx = av_buffer_ref(m.hw_device);
      m.codec->get_format = pick_format;
    } else {
      log(LogLevel::warn, "VideoToolbox unavailable, decoding in software");
    }
  }
  if (int r = avcodec_open2(m.codec, codec, nullptr); r < 0) return io_fail(path, "cannot open decoder for", r);

  const int rotation = stream_rotation(st);
  const bool swap = rotation == 90 || rotation == 270;
  dec->info_ = VideoInfo{swap ? m.codec->height : m.codec->width,
                         swap ? m.codec->width : m.codec->height,
                         m.fmt->duration > 0 ? m.fmt->duration / static_cast<double>(AV_TIME_BASE) : 0.0,
                         codec->name,
                         rotation};
  return dec;
}

Result<std::optional<VideoFrame>> VideoDecoder::next() {
  Impl& m = *impl_;
  for (;;) {
    int r = avcodec_receive_frame(m.codec, m.frame);
    if (r == AVERROR_EOF) return std::optional<VideoFrame>{};
    if (r == AVERROR_INVALIDDATA) {
      ++gaps_;
      log(LogLevel::warn, "corrupt frame skipped in '" + m.path.string() + "'");
      continue;
    }
    if (r < 0 && r != AVERROR(EAGAIN)) return io_fail(m.path, "decode error in", r);

    if (r == AVERROR(EAGAIN)) {
      if (m.sent_flush) return std::optional<VideoFrame>{};
      r = av_read_frame(m.fmt, m.packet);
      if (r == AVERROR_EOF) {
        avcodec_send_packet(m.codec, nullptr);
        m.sent_flush = true;
        continue;
      }
      if (r < 0) {
        // shortcut: a read error mid-file ends the clip like EOF; the frames so far are kept.
        ++gaps_;
        log(LogLevel::warn, "read error in '" + m.path.string() + "': " + av_message(r) + "; stopping there");
        avcodec_send_packet(m.codec, nullptr);
        m.sent_flush = true;
        continue;
      }
      if (m.packet->stream_index == m.stream) {
        int s = avcodec_send_packet(m.codec, m.packet);
        if (s < 0 && s != AVERROR(EAGAIN)) {
          ++gaps_;
          log(LogLevel::warn, "corrupt packet skipped in '" + m.path.string() + "': " + av_message(s));
        }
      }
      av_packet_unref(m.packet);
      continue;
    }

    // Got a frame.
    if ((m.frame->flags & AV_FRAME_FLAG_CORRUPT) || m.frame->decode_error_flags) {
      ++gaps_;
      log(LogLevel::warn, "damaged frame skipped in '" + m.path.string() + "'");
      av_frame_unref(m.frame);
      continue;
    }
    AVFrame* src = m.frame;
    if (m.frame->format == AV_PIX_FMT_VIDEOTOOLBOX) {
      av_frame_unref(m.sw_frame);
      if (int t = av_hwframe_transfer_data(m.sw_frame, m.frame, 0); t < 0) return io_fail(m.path, "GPU frame transfer failed for", t);
      src = m.sw_frame;
    }

    const int64_t ts = m.frame->best_effort_timestamp;
    double t = ts == AV_NOPTS_VALUE ? m.last_time_s + m.frame_step_s : ts * av_q2d(m.time_base);
    if (!m.have_origin) {
      m.origin_s = t;
      m.have_origin = true;
    }
    t -= m.origin_s;
    m.last_time_s = t + m.origin_s;

    const int w = src->width, h = src->height;
    m.sws = sws_getCachedContext(m.sws, w, h, static_cast<AVPixelFormat>(src->format), w, h, AV_PIX_FMT_RGB24,
                                 SWS_BILINEAR, nullptr, nullptr, nullptr);
    if (!m.sws) return std::unexpected(make_error(Errc::io, "cannot convert pixel format in '" + m.path.string() + "'"));
    std::vector<std::uint8_t> rgb(static_cast<size_t>(w) * h * 3);
    uint8_t* dst[1] = {rgb.data()};
    int dst_stride[1] = {w * 3};
    sws_scale(m.sws, src->data, src->linesize, 0, h, dst, dst_stride);
    av_frame_unref(m.frame);

    VideoFrame out{t, w, h, std::move(rgb)};
    if (info_.rotation_deg != 0) {
      out.rgb = rotate_rgb(out.rgb, w, h, info_.rotation_deg);
      if (info_.rotation_deg != 180) std::swap(out.width, out.height);
    }
    return std::optional<VideoFrame>(std::move(out));
  }
}

}  // namespace chaos
