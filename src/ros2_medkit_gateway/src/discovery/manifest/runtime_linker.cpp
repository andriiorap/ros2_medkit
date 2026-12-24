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

#include "ros2_medkit_gateway/discovery/manifest/runtime_linker.hpp"

#include "ros2_medkit_gateway/core/discovery/merge_types.hpp"
#include "ros2_medkit_gateway/core/http/warning_codes.hpp"
#include "ros2_medkit_gateway/gateway_node.hpp"

#include <algorithm>
#include <cstddef>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace ros2_medkit_gateway {
namespace discovery {

namespace {

/// Path-segment-boundary namespace match: "/nav" matches "/nav" and "/nav/sub" but NOT "/navigation"
bool namespace_matches(const std::string & actual_ns, const std::string & expected_ns) {
  if (actual_ns == expected_ns) {
    return true;
  }
  if (actual_ns.size() > expected_ns.size() && actual_ns.compare(0, expected_ns.size(), expected_ns) == 0 &&
      actual_ns[expected_ns.size()] == '/') {
    return true;
  }
  return false;
}

/// Extract the last path segment from a FQN (e.g., "/ns/node_name" -> "node_name")
std::string extract_node_name(const std::string & fqn) {
  auto pos = fqn.rfind('/');
  if (pos == std::string::npos) {
    return fqn;
  }
  return fqn.substr(pos + 1);
}

/// Extract namespace from a FQN (e.g., "/ns/sub/node" -> "/ns/sub", "/node" -> "/")
std::string extract_namespace(const std::string & fqn) {
  auto pos = fqn.rfind('/');
  if (pos == std::string::npos || pos == 0) {
    return "/";
  }
  return fqn.substr(0, pos);
}

/// Path-segment-boundary topic match: "/state" matches "/state/x" but NOT "/statement/x"
bool topic_path_matches(const std::string & topic, const std::string & topic_namespace) {
  if (topic == topic_namespace) {
    return true;
  }
  if (topic.size() > topic_namespace.size() && topic.compare(0, topic_namespace.size(), topic_namespace) == 0 &&
      topic[topic_namespace.size()] == '/') {
    return true;
  }
  return false;
}

/// Bind each app to at most one of its candidate nodes, and each node to at
/// most one app, so that as many apps as possible are bound.
///
/// This is maximum bipartite matching by augmenting paths (Kuhn's algorithm).
/// Apps are taken in order. An app gets its first free candidate, and only when
/// it has none are the apps holding its candidates moved to other nodes. A bound
/// app may move but never loses its binding to a later app, so the order of the
/// apps is their priority.
///
/// @param candidates For each app, the nodes it can bind to, one entry per FQN
/// @return For each app, the node it is bound to, or nullptr
std::vector<const App *> assign_nodes(const std::vector<std::vector<const App *>> & candidates) {
  std::vector<const App *> bound(candidates.size(), nullptr);
  std::map<std::string, size_t> holder;  // node FQN -> index of the app bound to it

  for (size_t start = 0; start < candidates.size(); ++start) {
    // Breadth-first over the apps that would have to move to let `start` in.
    struct Step {
      size_t app;        // the app that would take `node`
      const App * node;  // the node it would take
    };
    std::map<std::string, Step> reached;  // node FQN -> how the search got to it
    std::vector<size_t> queue{start};
    const App * free_node = nullptr;
    for (size_t next = 0; next < queue.size() && free_node == nullptr; ++next) {
      const size_t app = queue[next];
      for (const App * node : candidates[app]) {
        const auto & fqn = node->bound_fqn.value();
        if (!reached.emplace(fqn, Step{app, node}).second) {
          continue;
        }
        const auto held = holder.find(fqn);
        if (held == holder.end()) {
          free_node = node;
          break;
        }
        queue.push_back(held->second);
      }
    }

    // Walk back to `start`: each app on the way takes the node it reached and
    // hands the one it held to the app before it.
    while (free_node != nullptr) {
      const Step step = reached.at(free_node->bound_fqn.value());
      const App * handed_over = bound[step.app];
      bound[step.app] = step.node;
      holder[step.node->bound_fqn.value()] = step.app;
      free_node = handed_over;
    }
  }
  return bound;
}

}  // namespace

RuntimeLinker::RuntimeLinker(rclcpp::Node * node, bool filter_internal_nodes)
  : node_(node), filter_internal_nodes_(filter_internal_nodes) {
}

LinkingResult RuntimeLinker::link(const std::vector<App> & manifest_apps, const std::vector<App> & runtime_apps,
                                  const ManifestConfig & config,
                                  const std::unordered_set<std::string> & protected_ids) {
  LinkingResult result;

  // Track which runtime nodes have been matched
  std::set<std::string> matched_nodes;

  // The nodes each manifest app can bind to, sorted by FQN. Empty for an app
  // that is not linked at all.
  std::vector<std::vector<const App *>> candidates(manifest_apps.size());
  for (size_t i = 0; i < manifest_apps.size(); ++i) {
    const auto & manifest_app = manifest_apps[i];
    if (manifest_app.external.value_or(false) || !manifest_app.ros_binding.has_value() ||
        manifest_app.ros_binding->is_empty()) {
      continue;
    }
    const auto & binding = manifest_app.ros_binding.value();
    for (const auto & rt_app : runtime_apps) {
      if (!rt_app.bound_fqn.has_value()) {
        continue;
      }
      const auto & fqn = rt_app.bound_fqn.value();
      if (matches_binding(binding, fqn, extract_node_name(fqn), extract_namespace(fqn)) ||
          (!binding.topic_namespace.empty() && matches_topic_namespace(binding.topic_namespace, rt_app))) {
        candidates[i].push_back(&rt_app);
      }
    }
    // Sort by FQN for deterministic selection, one entry per node
    std::stable_sort(candidates[i].begin(), candidates[i].end(), [](const App * a, const App * b) {
      return a->bound_fqn.value() < b->bound_fqn.value();
    });
    candidates[i].erase(std::unique(candidates[i].begin(), candidates[i].end(),
                                    [](const App * a, const App * b) {
                                      return a->bound_fqn.value() == b->bound_fqn.value();
                                    }),
                        candidates[i].end());
  }

  const std::vector<const App *> bound = assign_nodes(candidates);
  for (size_t i = 0; i < manifest_apps.size(); ++i) {
    if (bound[i] != nullptr) {
      result.app_to_node[manifest_apps[i].id] = bound[i]->bound_fqn.value();
      result.node_to_app[bound[i]->bound_fqn.value()] = manifest_apps[i].id;
    }
  }

  // Process each manifest app
  for (size_t i = 0; i < manifest_apps.size(); ++i) {
    const auto & manifest_app = manifest_apps[i];
    App linked_app = manifest_app;  // Copy
    linked_app.is_online = false;

    // External apps don't need ROS binding
    if (manifest_app.external.value_or(false)) {
      result.linked_apps.push_back(linked_app);
      continue;
    }

    // If no ROS binding, app can't be linked
    if (!manifest_app.ros_binding.has_value() || manifest_app.ros_binding->is_empty()) {
      result.unlinked_app_ids.push_back(manifest_app.id);
      result.linked_apps.push_back(linked_app);
      continue;
    }

    if (bound[i] != nullptr) {
      const auto & match = *bound[i];
      const auto & match_fqn = match.bound_fqn.value();

      // Nodes bound to an earlier app were never this app's to choose from
      const auto choices = std::count_if(candidates[i].begin(), candidates[i].end(), [&](const App * node) {
        return matched_nodes.count(node->bound_fqn.value()) == 0;
      });
      if (choices > 1 && manifest_app.ros_binding->namespace_pattern == "*") {
        result.wildcard_multi_match++;
        log_warn("App '" + manifest_app.id + "' wildcard matched " + std::to_string(choices) + " nodes, selecting '" +
                 match_fqn + "'");
      }

      linked_app.bound_fqn = match_fqn;
      linked_app.is_online = true;
      // inherit_runtime_resources=false keeps the manifest's declaration of
      // what the app exposes: the binding still says which node it is, but the
      // node's live topics, services and actions are not copied onto it.
      if (config.inherit_runtime_resources) {
        enrich_app(linked_app, match);
      }
      matched_nodes.insert(match_fqn);

      log_debug("Linked app '" + manifest_app.id + "' to node '" + match_fqn + "'");
    } else {
      // Every node it matches is bound to another app, and none of those apps
      // has another node to move to.
      if (!candidates[i].empty()) {
        const auto & fqn = candidates[i].front()->bound_fqn.value();
        result.binding_conflicts++;
        result.warnings.push_back("App '" + manifest_app.id + "' cannot bind to '" + fqn +
                                  "' - already bound to app '" + result.node_to_app.at(fqn) + "'");
        log_warn(result.warnings.back());
      }
      result.unlinked_app_ids.push_back(manifest_app.id);
      log_debug("App '" + manifest_app.id + "' not linked (no matching node)");
    }

    result.linked_apps.push_back(linked_app);
  }

  // Find orphan nodes (runtime apps not matching any manifest app).
  //
  // The gateway's own in-process helper nodes and its parameter client node are
  // skipped WHILE the app filter removes them - the two are one setting,
  // discovery.runtime.filter_internal_nodes. With it on they are not entities,
  // so reporting them here would tell the operator to declare, in the manifest,
  // nodes that can never become apps, and the 'error' policy words that report
  // as an instruction ("Declare them in the manifest"). With it off they ARE
  // served as apps, and an unmanifested served app is precisely what
  // orphan_nodes and /health's orphan_count are for.
  //
  // The gateway's own node is never an orphan: the manifest describes the stack
  // the gateway diagnoses, so asking for the gateway to be declared there would
  // raise the report on every deployment. It is kept apart as an unlinked own
  // node. An empty self FQN, which is what a linker constructed without a node
  // has, matches nothing.
  const std::string self_fqn = node_ != nullptr ? node_->get_fully_qualified_name() : std::string();
  const std::string param_client_fqn = std::string("/") + ros2_common::kParamClientNodeName;
  const std::string watchdog_client_fqn = std::string("/") + ros2_common::kGraphWatchdogParamClientNodeName;
  const std::string beacon_client_fqn = std::string("/") + ros2_common::kParamBeaconNodeName;
  for (const auto & rt_app : runtime_apps) {
    if (!rt_app.bound_fqn.has_value() || matched_nodes.find(rt_app.bound_fqn.value()) != matched_nodes.end()) {
      continue;
    }
    const auto & fqn = rt_app.bound_fqn.value();
    if (filter_internal_nodes_ && (is_own_gateway_helper_node(fqn, self_fqn) || fqn == param_client_fqn ||
                                   fqn == watchdog_client_fqn || fqn == beacon_client_fqn)) {
      continue;
    }
    if (!self_fqn.empty() && fqn == self_fqn) {
      result.own_unlinked_nodes.push_back(fqn);
      continue;
    }
    result.orphan_nodes.push_back(fqn);
  }

  // Suppress runtime-origin apps that duplicate linked manifest apps (#307).
  // After merge_entities(), both manifest apps and runtime synthetic apps may
  // appear in the merged input. Remove runtime apps whose bound_fqn matches
  // a successfully linked manifest app to avoid duplicates.
  std::set<std::string> linked_fqns;
  for (const auto & [app_id, node_fqn] : result.app_to_node) {
    linked_fqns.insert(node_fqn);
  }

  auto it = std::remove_if(result.linked_apps.begin(), result.linked_apps.end(), [&](const App & app) {
    // Same two grounds the pipeline's orphan sweep uses, from the same set:
    // the owning layer declares its entities protected, or the source tag is
    // one the whitelist knows. Keying on the tag alone deleted entities from
    // any provider that stamped a tag the whitelist had never heard of.
    if (protected_ids.count(app.id) > 0 || is_protected_source(app.source)) {
      return false;
    }
    if (!app.bound_fqn.has_value()) {
      return false;  // Keep apps without bound_fqn
    }
    return linked_fqns.count(app.bound_fqn.value()) > 0;  // Remove if FQN is linked
  });
  result.linked_apps.erase(it, result.linked_apps.end());

  // Log summary
  log_info("Runtime linking: " + result.summary());

  // Handle orphan nodes according to policy
  if (!result.orphan_nodes.empty()) {
    switch (config.unmanifested_nodes) {
      case ManifestConfig::UnmanifestedNodePolicy::IGNORE:
        log_debug("Ignoring " + std::to_string(result.orphan_nodes.size()) + " orphan nodes");
        break;

      case ManifestConfig::UnmanifestedNodePolicy::WARN:
        for (const auto & orphan : result.orphan_nodes) {
          log_warn("Orphan node (not in manifest): " + orphan);
        }
        break;

      case ManifestConfig::UnmanifestedNodePolicy::ERROR:
        log_error("Orphan nodes detected with 'error' policy: " + std::to_string(result.orphan_nodes.size()) +
                  " node(s) are not declared in the manifest. The gateway keeps serving; they are reported on "
                  "GET /health as a '" +
                  std::string(WARN_UNMANIFESTED_NODES) + "' warning.");
        break;

      case ManifestConfig::UnmanifestedNodePolicy::INCLUDE_AS_ORPHAN:
        log_info("Including " + std::to_string(result.orphan_nodes.size()) +
                 " orphan node(s), same as the 'warn' policy but logged at info level");
        break;
    }
  }

  last_result_ = result;
  return result;
}

bool RuntimeLinker::matches_binding(const App::RosBinding & binding, const std::string & node_fqn,
                                    const std::string & /*node_name*/, const std::string & node_namespace) const {
  // Check node name match using last FQN segment (exact match only)
  if (binding.node_name.empty()) {
    return false;
  }

  std::string actual_name = extract_node_name(node_fqn);
  if (actual_name != binding.node_name) {
    return false;
  }

  // Check namespace match
  if (binding.namespace_pattern == "*") {
    // Wildcard matches any namespace
    return true;
  }

  // Normalize namespaces for comparison
  std::string expected_ns = binding.namespace_pattern.empty() ? "/" : binding.namespace_pattern;
  std::string actual_ns = node_namespace.empty() ? "/" : node_namespace;

  // Path-segment-boundary match
  return namespace_matches(actual_ns, expected_ns);
}

bool RuntimeLinker::matches_topic_namespace(const std::string & topic_ns, const App & runtime_app) const {
  // Check if any topic matches with path-segment boundary
  for (const auto & topic : runtime_app.topics.publishes) {
    if (topic_path_matches(topic, topic_ns)) {
      return true;
    }
  }
  for (const auto & topic : runtime_app.topics.subscribes) {
    if (topic_path_matches(topic, topic_ns)) {
      return true;
    }
  }
  return false;
}

void RuntimeLinker::enrich_app(App & app, const App & runtime_app) {
  app.topics = runtime_app.topics;
  app.services = runtime_app.services;
  app.actions = runtime_app.actions;
}

bool RuntimeLinker::is_app_online(const std::string & app_id) const {
  return last_result_.app_to_node.find(app_id) != last_result_.app_to_node.end();
}

std::optional<std::string> RuntimeLinker::get_bound_node(const std::string & app_id) const {
  auto it = last_result_.app_to_node.find(app_id);
  if (it != last_result_.app_to_node.end()) {
    return it->second;
  }
  return std::nullopt;
}

std::optional<std::string> RuntimeLinker::get_app_for_node(const std::string & node_fqn) const {
  auto it = last_result_.node_to_app.find(node_fqn);
  if (it != last_result_.node_to_app.end()) {
    return it->second;
  }
  return std::nullopt;
}

void RuntimeLinker::log_info(const std::string & msg) const {
  if (node_) {
    RCLCPP_INFO(node_->get_logger(), "%s", msg.c_str());
  }
}

void RuntimeLinker::log_debug(const std::string & msg) const {
  if (node_) {
    RCLCPP_DEBUG(node_->get_logger(), "%s", msg.c_str());
  }
}

void RuntimeLinker::log_warn(const std::string & msg) const {
  if (node_) {
    RCLCPP_WARN(node_->get_logger(), "%s", msg.c_str());
  }
}

void RuntimeLinker::log_error(const std::string & msg) const {
  if (node_) {
    RCLCPP_ERROR(node_->get_logger(), "%s", msg.c_str());
  }
}

}  // namespace discovery
}  // namespace ros2_medkit_gateway
