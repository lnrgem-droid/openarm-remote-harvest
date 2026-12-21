#pragma once
#include <charconv>
#include <cstdint>
#include <string>
#include <cmath>
#include <vector>

namespace openarm_gravity_pd_control {
// Serialized by the driver's target mutex. Source and driver share a monotonic clock.
struct JogDriverGuard {
  bool owned = false, hold = false, latched = false, rebase = false;
  bool contact_hold = false, continuous = false, verified = false;

  // A restricted lease may only inherit a settled, identical driver reference.
  // Return mode 5 only after this check. Mode 1 is not an acknowledgement.
  int mode() const {
    if (!owned) return 0;
    if (hold) return latched ? 2 : (continuous ? 4 : 1);
    return continuous ? (rebase ? 4 : 5) : 1;
  }
  // No new assistance may be armed by an ACT claim. Require the same
  // control law on the immediately preceding ordinary FOLLOW cycle.
  static bool compatible(int64_t now, int64_t previous, bool previous_assist,
                         bool configured_assist, bool haptics) {
    return previous>0 && now>=previous && now-previous<=33333333 &&
      !haptics && previous_assist==configured_assist;
  }
  static bool permitsTracking(bool override_active, int confirmed_mode) {
    return !override_active || confirmed_mode == 5;
  }
  bool inherit(int64_t now, bool initialized, bool pending,
               const std::vector<double>& command, const std::vector<double>& target,
               double last_grip, double next_grip) {
    if (!continuous || !owned || hold || !rebase) return false;
    if (!initialized || pending || command.size()!=7 || command!=target ||
        !(last_grip>=0 && last_grip<=1) || last_grip!=next_grip) {
      stop(now);
      return false;
    }
    for (double v:command) if (!std::isfinite(v)) {stop(now); return false;}
    rebase=false;
    return true;
  }
  int64_t last = 0, cutoff = 0, permit = 0;
  std::string lease;

  bool holdArmAtFeedback(bool feedback_recovered = false) const {
    return verified || !permit || contact_hold || feedback_recovered;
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
      owned = hold = latched = rebase = contact_hold = continuous = verified = false;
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
    const bool next_verified = tag.size()>=3 && tag.compare(tag.size()-3,3,"/c6")==0;
    const bool next_continuous = next_verified || (tag.size()>=3 && tag.compare(tag.size()-3,3,"/c4")==0);
    if (owned && !hold && verified!=next_verified) return false;
    const char* end_time = tag.data()+tag.size()-(next_continuous ? 3 : 0);
    if (next_continuous && (end==std::string::npos || end+1>=tag.size()-3)) return false;
    if (owned && !hold && next_continuous!=continuous) return false;
    int64_t expires = 0;
    if (end!=std::string::npos) {
      const auto value = std::from_chars(tag.data()+end+1, end_time, expires);
      if (value.ec!=std::errc{} || value.ptr!=end_time ||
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
    if (next_continuous && hold) return false;
    if (next_verified && source==last && expires!=permit) return false;
    verified = next_verified;
    continuous = next_continuous;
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
