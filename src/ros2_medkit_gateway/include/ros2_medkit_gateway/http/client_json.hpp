// Copyright 2026 bburda
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <cstddef>
#include <limits>
#include <optional>
#include <string>

#include "ros2_medkit_gateway/core/aggregation/peer_json.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/models/error_info.hpp"

namespace ros2_medkit_gateway {
namespace http {

/// Refuse JSON text a client sent when it nests deeper than kMaxPeerJsonDepth.
///
/// Call it before parsing. Parsing is safe at any depth, but copying or
/// serializing the parsed value recurses once per level, so a few hundred
/// kilobytes of `[` would overflow the stack of the request thread.
///
/// Only the depth is bounded. The number of values is not: a client may write
/// a large array (an image, a point cloud), and the body size limit covers it.
inline std::optional<ErrorInfo> refuse_deep_json(const std::string & text) {
  if (judge_peer_json(text, kMaxPeerJsonDepth, std::numeric_limits<size_t>::max()) == PeerJsonShape::kAcceptable) {
    return std::nullopt;
  }
  ErrorInfo info;
  info.code = ERR_INVALID_REQUEST;
  info.message = "JSON nests deeper than " + std::to_string(kMaxPeerJsonDepth) + " levels";
  info.http_status = 400;
  return info;
}

}  // namespace http
}  // namespace ros2_medkit_gateway
