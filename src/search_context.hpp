#pragma once

#include "hybrid_astar/state_discretizer.hpp"
#include "search_cost.hpp"

#include <cstddef>
#include <cmath>
#include <optional>
#include <queue>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace hybrid_astar::detail {

struct SearchNode {
    Pose2D pose;
    std::optional<std::size_t> parent;
    double steering_angle;
    double arc_length;
    double h;
    StateKey key{};  // Includes arrival direction and steering index.
    long double g{};
};

struct OpenEntry {
    long double f;
    double h;
    std::size_t sequence;
    std::size_t node_index;
};

struct OpenEntryCompare {
    bool operator()(const OpenEntry& left, const OpenEntry& right) const noexcept
    {
        return std::tie(left.f, left.h, left.sequence) > std::tie(right.f, right.h, right.sequence);
    }
};

struct SearchContext {
    bool tryRelax(const StateKey& key, long double g, SearchNode node)
    {
        if (!std::isfinite(g) || !std::isfinite(node.h) || g < 0 || node.h < 0) {
            return false;
        }
        const auto found = best_g.find(key);
        if (found != best_g.end() && (g >= found->second || found->second - g <= 1e-12L)) {
            return false;
        }
        best_g.insert_or_assign(key, g);
        node.key = key;
        node.g = g;
        const auto index = nodes.size();
        nodes.push_back(node);
        open.push({addCosts(g, node.h), node.h, next_sequence++, index});
        return true;
    }

    bool isCurrent(const StateKey& key, long double g) const
    {
        const auto best = best_g.find(key);
        if (best == best_g.end() || g != best->second) {
            return false;
        }
        const auto expanded = expanded_g.find(key);
        return expanded == expanded_g.end() || g < expanded->second;
    }

    void markExpanded(const StateKey& key, long double g)
    {
        expanded_g.insert_or_assign(key, g);
    }

    std::vector<SearchNode> nodes;
    std::priority_queue<OpenEntry, std::vector<OpenEntry>, OpenEntryCompare> open;

private:
    std::unordered_map<StateKey, long double, StateKeyHash> best_g;
    std::unordered_map<StateKey, long double, StateKeyHash> expanded_g;
    std::size_t next_sequence{};
};

}  // namespace hybrid_astar::detail
