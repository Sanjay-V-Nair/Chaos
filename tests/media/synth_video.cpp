#include "synth_video.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/display.h>
}

#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>

namespace chaos::test {
namespace {
void check(int r, const char* what) {
  if (r < 0) throw std::runtime_error(std::string("synth_video: ") + what + " failed: " + std::to_string(r));
}

void drain(AVCodecContext* enc, AVFormatContext* fmt, AVStream* st, AVPacket* pkt) {
  while (avcodec_receive_packet(enc, pkt) == 0) {
    if (pkt->duration == 0) pkt->duration = 20;  // ms; a zero-length last sample reads back as missing
    av_packet_rescale_ts(pkt, enc->time_base, st->time_base);
    pkt->stream_index = st->index;
    check(av_interleaved_write_frame(fmt, pkt), "write frame");
  }
}
}  // namespace

void write_test_video(const std::filesystem::path& path, int width, int height, std::span<const double> times_s,
                      int rotation_deg) {
  AVFormatContext* fmt = nullptr;
  check(avformat_alloc_output_context2(&fmt, nullptr, "mp4", path.c_str()), "alloc output");
  const AVCodec* codec = avcodec_find_encoder(AV_CODEC_ID_MPEG4);
  AVStream* st = avformat_new_stream(fmt, nullptr);
  AVCodecContext* enc = avcodec_alloc_context3(codec);
  enc->width = width;
  enc->height = height;
  enc->pix_fmt = AV_PIX_FMT_YUV420P;
  enc->time_base = {1, 1000};
  enc->gop_size = 1;
  enc->max_b_frames = 0;
  enc->bit_rate = 400000;
  if (fmt->oformat->flags & AVFMT_GLOBALHEADER) enc->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
  check(avcodec_open2(enc, codec, nullptr), "open encoder");
  check(avcodec_parameters_from_context(st->codecpar, enc), "copy params");
  st->time_base = {1, 1000};
  if (rotation_deg != 0) {
    AVPacketSideData* sd = av_packet_side_data_new(&st->codecpar->coded_side_data, &st->codecpar->nb_coded_side_data,
                                                   AV_PKT_DATA_DISPLAYMATRIX, 9 * sizeof(int32_t), 0);
    av_display_rotation_set(reinterpret_cast<int32_t*>(sd->data), rotation_deg);  // takes a clockwise angle
  }
  check(avio_open(&fmt->pb, path.c_str(), AVIO_FLAG_WRITE), "open file");
  check(avformat_write_header(fmt, nullptr), "write header");

  AVFrame* frame = av_frame_alloc();
  frame->format = enc->pix_fmt;
  frame->width = width;
  frame->height = height;
  check(av_frame_get_buffer(frame, 0), "frame buffer");
  AVPacket* pkt = av_packet_alloc();
  for (size_t i = 0; i < times_s.size(); ++i) {
    check(av_frame_make_writable(frame), "writable");
    const int grey = 20 + 20 * static_cast<int>(i);
    for (int y = 0; y < height; ++y) std::memset(frame->data[0] + y * frame->linesize[0], y < 8 ? 235 : grey, width);
    for (int y = 0; y < height / 2; ++y) {
      std::memset(frame->data[1] + y * frame->linesize[1], 128, width / 2);
      std::memset(frame->data[2] + y * frame->linesize[2], 128, width / 2);
    }
    frame->pts = std::llround(times_s[i] * 1000.0);
    check(avcodec_send_frame(enc, frame), "send frame");
    drain(enc, fmt, st, pkt);
  }
  check(avcodec_send_frame(enc, nullptr), "flush");
  drain(enc, fmt, st, pkt);
  check(av_write_trailer(fmt), "trailer");
  av_packet_free(&pkt);
  av_frame_free(&frame);
  avcodec_free_context(&enc);
  avio_closep(&fmt->pb);
  avformat_free_context(fmt);
}

}  // namespace chaos::test
