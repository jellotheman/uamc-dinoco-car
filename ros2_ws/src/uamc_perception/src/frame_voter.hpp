// Frame voting (T8b, D5): an item is confirmed when it was seen in at least `required` of the
// last `window` processed frames. Signs and lights use 3 of 5, pedestrians and obstacle cars
// 2 of 3. Pure C++ with no ROS; the one voting implementation for every observation kind.
#pragma once

#include <deque>
#include <map>
#include <string>
#include <vector>

namespace uamc::observation
{

struct VoteRule
{
  int window = 5;    ///< processed frames looked back over, including the current one
  int required = 3;  ///< frames that must contain the item
};

/// One item seen in the current frame: what it is (the voting key), how sure the detector was,
/// and the caller's own index so the confirmed vote can name the item it came from.
struct Hit
{
  std::string key;
  double confidence = 0.0;
  size_t index = 0;
};

struct Vote
{
  std::string key;
  int votes = 0;            ///< frames of the window that contained the key
  int window = 0;           ///< the rule's window (the denominator reported to consumers)
  bool confirmed = false;   ///< votes >= required
  bool present = false;     ///< the key is in the current frame
  double confidence = 0.0;  ///< mean confidence over the window frames that contained it
  size_t index = 0;         ///< the current frame's best hit for the key (valid when present)
};

class FrameVoter
{
public:
  /// A rule with `window < 1`, `required < 1` or `required > window` is clamped into range.
  explicit FrameVoter(VoteRule rule);

  /// Add one processed frame (an empty frame counts: nothing was seen in it). Returns a Vote for
  /// every key that has at least one vote in the window, confirmed or not, ordered by key.
  std::vector<Vote> push(const std::vector<Hit> & hits);

  /// Forget every frame, for example after a gap in the image stream.
  void reset() {frames_.clear();}

  const VoteRule & rule() const {return rule_;}

private:
  struct Seen
  {
    double confidence = 0.0;
    size_t index = 0;
  };
  VoteRule rule_;
  std::deque<std::map<std::string, Seen>> frames_;
};

}  // namespace uamc::observation
