#pragma once
#include <charconv>
#include <cstdint>
#include <string>

namespace openarm_gravity_pd_control {
// Serialized by the driver's target mutex. Source and driver share a monotonic clock.
struct JogDriverGuard {
  bool owned = false, hold = false, latched = false, rebase = false;
  bool contact_hold = false;
  int64_t last = 0, cutoff = 0, permit = 0;
  std::string lease;

  bool holdArmAtFeedback(bool feedback_recovered = false) const {
    return !permit || contact_hold || feedback_recovered;
  }

  void stop(int64_t now) {
    if (!hold) cutoff = now;
    hold = owned = true;
  }
  void tick(int64_t now, bool healthy) {
    if (owned && (!healthy || now < last || now-last >= 100000000 || (permit && now >= permit))) stop(now);
  }
  bool accept(const std::string& tag, int64_t now, bool available) {
    if (tag == "act-hold" || tag == "act-hold-contact") {
      if (tag == "act-hold-contact" && !contact_hold) {
        contact_hold = true;
        latched = false;
      }
      stop(now);
      cutoff = now;
      return false;
    }
    if (tag == "act-exit") {
      if (owned && !(hold && latched)) return false;
      owned = hold = latched = rebase = contact_hold = false;
      permit = 0;
      cutoff = now;
      return true;
    }
    if (tag.compare(0,8,"act-run/") != 0) return !owned && tag.compare(0,4,"act-") != 0;
    const auto split = tag.find('/',8);
    if (split == std::string::npos) return false;
    const auto end = tag.find('/', split+1);
    const auto id = tag.substr(split+1, end==std::string::npos ? end : end-split-1);
    if (id.size()!=32) return false;
    int64_t expires = 0;
    if (end!=std::string::npos) {
      const auto value = std::from_chars(tag.data()+end+1, tag.data()+tag.size(), expires);
      if (value.ec!=std::errc{} || value.ptr!=tag.data()+tag.size() ||
          expires<=now || expires-now>100000000) return false;
    }
    if (owned && !hold && lease==id && permit && !expires) return false;
    if (id.find_first_not_of("0123456789abcdef") != std::string::npos) return false;
    int64_t source = 0;
    const auto parsed = std::from_chars(tag.data()+8,tag.data()+split,source);
    if (parsed.ec != std::errc{} || parsed.ptr != tag.data()+split || !available ||
        source <= cutoff || source < last || source > now || now-source >= 100000000) return false;
    tick(now,true);
    if (owned && (hold ? (!latched || lease == id || source <= cutoff) : lease != id)) return false;
    rebase = rebase || !owned || hold;
    contact_hold=false;
    lease=id;
    last=source;
    permit=expires;
    owned=true;
    hold=latched=false;
    return true;
  }
};
}
