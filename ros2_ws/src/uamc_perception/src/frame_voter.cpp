#include "frame_voter.hpp"

#include <algorithm>

namespace uamc::observation
{

FrameVoter::FrameVoter(VoteRule rule)
: rule_(rule)
{
  rule_.window = std::max(1, rule_.window);
  rule_.required = std::min(std::max(1, rule_.required), rule_.window);
}

std::vector<Vote> FrameVoter::push(const std::vector<Hit> & hits)
{
  std::map<std::string, Seen> frame;
  for (const auto & hit : hits) {
    const auto found = frame.find(hit.key);
    if (found == frame.end() || hit.confidence > found->second.confidence) {
      frame[hit.key] = {hit.confidence, hit.index};
    }
  }
  frames_.push_back(std::move(frame));
  while (static_cast<int>(frames_.size()) > rule_.window) {
    frames_.pop_front();
  }

  struct Total
  {
    int votes = 0;
    double confidence = 0.0;
  };
  std::map<std::string, Total> totals;
  for (const auto & past : frames_) {
    for (const auto & [key, seen] : past) {
      auto & total = totals[key];
      ++total.votes;
      total.confidence += seen.confidence;
    }
  }
  std::vector<Vote> votes;
  for (const auto & [key, total] : totals) {
    Vote vote;
    vote.key = key;
    vote.votes = total.votes;
    vote.window = rule_.window;
    vote.confirmed = total.votes >= rule_.required;
    vote.confidence = total.confidence / total.votes;
    const auto now = frames_.back().find(key);
    vote.present = now != frames_.back().end();
    if (vote.present) {
      vote.index = now->second.index;
    }
    votes.push_back(std::move(vote));
  }
  return votes;
}

}  // namespace uamc::observation
