#include "app/file_dialog.h"

#import <AppKit/AppKit.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>

#include <filesystem>

namespace chaos {
namespace {

NSArray<UTType*>* types_of(PathKind kind) {
  NSMutableArray<UTType*>* types = [NSMutableArray array];
  const auto extension = [&](NSString* e) {
    if (UTType* t = [UTType typeWithFilenameExtension:e]) [types addObject:t];
  };
  switch (kind) {
    case PathKind::folder: break;
    case PathKind::video:  // a still image is a one-frame video to FFmpeg
      [types addObjectsFromArray:@[ UTTypeMovie, UTTypeImage ]];
      extension(@"mkv"), extension(@"webm");
      break;
    case PathKind::rig: extension(@"fbx"); break;
    case PathKind::image: [types addObject:UTTypeImage]; break;
    case PathKind::clip: extension(@"chaos"); break;
  }
  return types;
}

NSURL* start_folder(const std::string& start) {
  std::error_code ec;
  std::filesystem::path p = start;
  if (!std::filesystem::is_directory(p, ec)) p = p.parent_path();
  if (p.empty() || !std::filesystem::is_directory(p, ec)) return nil;
  return [NSURL fileURLWithPath:@(p.c_str()) isDirectory:YES];
}

}  // namespace

std::optional<std::string> pick_path(PathKind kind, const std::string& start) {
  @autoreleasepool {
    NSWindow* window = NSApp.keyWindow;
    NSOpenPanel* panel = [NSOpenPanel openPanel];
    panel.canChooseDirectories = kind == PathKind::folder;
    panel.canChooseFiles = kind != PathKind::folder;
    panel.canCreateDirectories = YES;
    if (kind != PathKind::folder) panel.allowedContentTypes = types_of(kind);
    if (NSURL* url = start_folder(start)) panel.directoryURL = url;
    const NSModalResponse answer = [panel runModal];
    [window makeKeyAndOrderFront:nil];  // the app window does not take the keyboard back by itself
    if (answer != NSModalResponseOK || !panel.URL) return std::nullopt;
    return std::string(panel.URL.fileSystemRepresentation);
  }
}

}  // namespace chaos
