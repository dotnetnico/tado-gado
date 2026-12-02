#include "auto_proxy.h"

#include <cstring>

#include "advice.h"

namespace tadogado {

namespace {

// Kept in flash and sent to the other node. At most one of the first four is set.
constexpr uint8_t kAdded = 1;     // Auto put the device on the list.
constexpr uint8_t kNever = 2;     // The user wants it off the list.
constexpr uint8_t kRejected = 4;  // Auto took it off as unneeded, and leaves it off.
constexpr uint8_t kAlways = 8;    // The user wants it on the list.
constexpr uint8_t kChoices = kAdded | kNever | kRejected | kAlways;
// The direction of a device that is on the list, a ProxyDirection.
constexpr int kDirectionShift = 4;
constexpr uint8_t kDirectionMask = 0x30;
constexpr uint8_t kStored = kChoices | kDirectionMask;
// Only in this node's memory: auto took it off, and waits before it adds it again.
constexpr uint8_t kCooling = 0x40;
// What auto decides, rather than the user: the deciding node keeps its own.
constexpr uint8_t kDecided = kAdded | kRejected;

constexpr float kAutoRemoveAtDuty = 0.9f;

bool samePrefix(const uint8_t* a, const uint8_t* b) { return std::memcmp(a, b, kPrefixLen) == 0; }

uint8_t directionBits(ProxyDirection direction) {
  return static_cast<uint8_t>(static_cast<uint8_t>(direction) << kDirectionShift);
}

ProxyDirection directionIn(uint8_t flags) {
  return static_cast<ProxyDirection>((flags & kDirectionMask) >> kDirectionShift);
}

const Advice* adviceFor(const Advice* advice, size_t count, AdviceKind kind, const uint8_t* prefix) {
  for (size_t i = 0; i < count; i++) {
    if (advice[i].kind == kind && advice[i].hasDevice && samePrefix(advice[i].device, prefix)) {
      return &advice[i];
    }
  }
  return nullptr;
}

ProxyDirection directionOf(const LinkMonitor& monitor, const uint8_t* prefix) {
  if (!monitor.proxiesUplink(prefix)) {
    return ProxyDirection::ToValve;
  }
  return monitor.proxiesDownlink(prefix) ? ProxyDirection::Both : ProxyDirection::ToBridge;
}

// The ACK rate of the directions the proxy serves for the device, the worse of the two
// if both. False unless each has kAdviceMinFrames frames.
bool servedRate(const LinkTotals& day, ProxyDirection direction, float& rate, uint32_t& frames) {
  rate = 1.0f;
  frames = 0;
  const uint32_t down = day.downlinksAcked + day.downlinksUnacked;
  const uint32_t up = day.uplinksAcked + day.uplinksUnacked;
  if (direction != ProxyDirection::ToBridge) {
    if (down < kAdviceMinFrames) {
      return false;
    }
    rate = static_cast<float>(day.downlinksAcked) / static_cast<float>(down);
    frames = down;
  }
  if (direction != ProxyDirection::ToValve) {
    if (up < kAdviceMinFrames) {
      return false;
    }
    const float upRate = static_cast<float>(day.uplinksAcked) / static_cast<float>(up);
    if (frames == 0 || upRate < rate) {
      rate = upRate;
      frames = up;
    }
  }
  return true;
}

uint16_t stampAt(const uint8_t* data) { return static_cast<uint16_t>(data[0] | data[1] << 8); }

// The checks load() and merge() share.
bool wellFormed(const uint8_t* data, size_t length) {
  if (length < kAutoHeaderLen || (data[0] & ~(1 | kAutoSenderDecides)) != 0 || data[3] > kAutoEntries ||
      length != kAutoHeaderLen + data[3] * kAutoEntryLen) {
    return false;
  }
  for (size_t i = 0; i < data[3]; i++) {
    const uint8_t flags = data[kAutoHeaderLen + i * kAutoEntryLen + kPrefixLen];
    const uint8_t choice = flags & kChoices;
    if ((flags & ~kStored) != 0 || (choice & (choice - 1)) != 0 ||
        ((flags & kDirectionMask) >> kDirectionShift) > kProxyDirectionLast) {
      return false;  // A flag this version does not know, or two choices at once.
    }
  }
  return true;
}

}  // namespace

uint16_t AutoProxy::nextStamp() { return ++clock_; }

void AutoProxy::seeStamp(uint16_t stamp) {
  if (stamp > clock_) {
    clock_ = stamp;
  }
}

void AutoProxy::setEnabled(bool enabled) {
  enabledStamp_ = nextStamp();
  if (enabled != enabled_) {
    enabled_ = enabled;
    forget();
  }
}

AutoProxy::Entry* AutoProxy::find(const uint8_t* prefix) {
  for (Entry& entry : entries_) {
    if (entry.used && samePrefix(entry.prefix, prefix)) {
      return &entry;
    }
  }
  return nullptr;
}

const AutoProxy::Entry* AutoProxy::find(const uint8_t* prefix) const {
  for (const Entry& entry : entries_) {
    if (entry.used && samePrefix(entry.prefix, prefix)) {
      return &entry;
    }
  }
  return nullptr;
}

// The entry of the device, new if need be. A full table makes way with an entry that
// holds nothing to keep: no choice, no verdict under way, and no stamp the other node may
// not have heard of yet. nullptr if there is none.
AutoProxy::Entry* AutoProxy::entryFor(const uint8_t* prefix, uint64_t nowUs) {
  Entry* entry = find(prefix);
  if (entry != nullptr) {
    return entry;
  }
  Entry* spare = nullptr;
  for (Entry& candidate : entries_) {
    if (!candidate.used) {
      spare = &candidate;
      break;
    }
    const uint64_t stampedUs = candidate.stampedS * 1000000ULL;
    const bool heard = candidate.stamp == 0 || (nowUs >= stampedUs && nowUs - stampedUs >= kAutoStampKeepUs);
    if (spare == nullptr && candidate.flags == 0 && candidate.streak == 0 && heard) {
      spare = &candidate;
    }
  }
  if (spare == nullptr) {
    return nullptr;
  }
  *spare = Entry{};
  spare->used = true;
  std::memcpy(spare->prefix, prefix, kPrefixLen);
  return spare;
}

void AutoProxy::stampEntry(Entry& entry, uint64_t nowUs) {
  entry.stampedS = static_cast<uint32_t>(nowUs / 1000000ULL);
  entry.pending = Verdict::None;
  entry.streak = 0;
  entry.changedUs = 0;  // The user's doing: nothing for auto to wait for.
}

void AutoProxy::forget() {
  for (Entry& entry : entries_) {
    entry.pending = Verdict::None;
    entry.streak = 0;
  }
  dutyStreak_ = 0;
}

ProxyControl AutoProxy::control(const LinkMonitor& monitor, const uint8_t* prefix) const {
  const Entry* entry = find(prefix);
  const uint8_t flags = entry != nullptr ? entry->flags : 0;
  if ((flags & kNever) != 0) {
    return ProxyControl::Never;
  }
  if ((flags & kAlways) != 0) {
    return ProxyControl::Always;
  }
  if ((flags & kDecided) != 0 || (entry != nullptr && entry->stamp != 0)) {
    return ProxyControl::Auto;
  }
  // On the list from before there was a choice: the user's.
  return monitor.isProxied(prefix) ? ProxyControl::Always : ProxyControl::Auto;
}

bool AutoProxy::autoAdded(const uint8_t* prefix) const {
  const Entry* entry = find(prefix);
  return entry != nullptr && (entry->flags & kAdded) != 0;
}

bool AutoProxy::rejected(const uint8_t* prefix) const {
  const Entry* entry = find(prefix);
  return entry != nullptr && (entry->flags & kRejected) != 0;
}

bool AutoProxy::setControl(LinkMonitor& monitor, const uint8_t* prefix, ProxyControl control,
                           ProxyDirection direction, uint64_t nowUs) {
  const bool listed = monitor.isProxied(prefix);
  if (control == ProxyControl::Always && !listed && monitor.proxiedCount() >= kMaxProxied) {
    return false;
  }
  Entry* entry = entryFor(prefix, nowUs);
  if (entry == nullptr) {
    return false;
  }
  switch (control) {
    case ProxyControl::Always:
      monitor.setProxied(prefix, true, direction);
      entry->flags = kAlways | directionBits(direction);
      break;
    case ProxyControl::Never:
      monitor.setProxied(prefix, false);
      entry->flags = kNever;
      break;
    case ProxyControl::Auto:
      entry->flags = listed ? static_cast<uint8_t>(kAdded | directionBits(directionOf(monitor, prefix))) : 0;
      break;
  }
  entry->stamp = nextStamp();
  stampEntry(*entry, nowUs);
  return true;
}

bool AutoProxy::takeOff(LinkMonitor& monitor, const uint8_t* prefix, uint64_t nowUs) {
  Entry* entry = entryFor(prefix, nowUs);
  if (entry == nullptr) {
    return false;
  }
  monitor.setProxied(prefix, false);
  entry->flags = 0;
  entry->stamp = nextStamp();
  stampEntry(*entry, nowUs);
  return true;
}

bool AutoProxy::reconcile(LinkMonitor& monitor) const {
  bool changed = false;
  // Off first, so a full list has room for what goes on.
  for (const Entry& entry : entries_) {
    if (entry.used && (entry.flags & (kAdded | kAlways)) == 0 && monitor.isProxied(entry.prefix)) {
      monitor.setProxied(entry.prefix, false);
      changed = true;
    }
  }
  for (const Entry& entry : entries_) {
    if (!entry.used || (entry.flags & (kAdded | kAlways)) == 0) {
      continue;
    }
    const ProxyDirection direction = directionIn(entry.flags);
    if ((!monitor.isProxied(entry.prefix) || directionOf(monitor, entry.prefix) != direction) &&
        monitor.setProxied(entry.prefix, true, direction)) {
      changed = true;
    }
  }
  return changed;
}

bool AutoProxy::evaluate(LinkMonitor& monitor, const ProxyEngine* engine, bool deciding, uint64_t nowUs,
                         AutoDecision& out) {
  if (!enabled_ || !deciding) {
    forget();
    return false;
  }
  if (nowUs < nextEvalUs_) {
    return false;
  }
  nextEvalUs_ = nowUs + kAutoEvalUs;

  for (Entry& entry : entries_) {
    if (!entry.used) {
      continue;
    }
    if ((entry.flags & kAdded) != 0 && !monitor.isProxied(entry.prefix)) {
      entry.flags = 0;  // The list was full when it should have gone back on.
    }
    if ((entry.flags & kCooling) != 0 && nowUs - entry.changedUs >= kAutoCooldownUs) {
      entry.flags &= static_cast<uint8_t>(~kCooling);
    }
  }

  Advice advice[kMaxAdvice];
  const size_t adviceCount = computeAdvice({&monitor, engine, nullptr, nowUs}, advice, kMaxAdvice);
  const bool proxying = engine != nullptr && engine->proxyMode();
  const bool fullWindow = monitor.dayCoveredUs(nowUs) >= kAutoMinWindowUs;
  float duty = 0.0f;
  if (engine != nullptr) {
    duty = static_cast<float>(engine->duty().usedUs(nowUs)) / static_cast<float>(DutyCycleLimiter::kBudgetUs);
  }
  const bool roomToAdd = duty < kAutoAddBelowDuty && monitor.proxiedCount() < kMaxProxied;

  // The device to change, if any. Unneeded goes first, then an addition, the worst link
  // first, then a link that recovered.
  Entry* chosen = nullptr;
  Verdict chosenVerdict = Verdict::None;
  float chosenRate = 0.0f;
  uint32_t chosenFrames = 0;
  const auto rank = [](Verdict v) {
    return v == Verdict::Unneeded ? 3 : v == Verdict::AddToValve || v == Verdict::AddToBridge ? 2 : 1;
  };
  bool counted[kAutoEntries] = {};

  for (size_t i = 0; i < kMaxDevices; i++) {
    const DeviceLink& link = monitor.devices()[i];
    if (!link.used || (monitor.hasBridge() && samePrefix(link.prefix, monitor.bridge()))) {
      continue;
    }
    Entry* entry = find(link.prefix);
    const uint8_t flags = entry != nullptr ? entry->flags : 0;
    Verdict verdict = Verdict::None;
    float rate = 0.0f;
    uint32_t frames = 0;
    if (monitor.isProxied(link.prefix)) {
      if ((flags & kAdded) != 0) {
        const Advice* unneeded = adviceFor(advice, adviceCount, AdviceKind::ProxyUnneeded, link.prefix);
        if (unneeded != nullptr) {
          verdict = Verdict::Unneeded;
          rate = static_cast<float>(unneeded->count) / static_cast<float>(unneeded->total);
          frames = unneeded->total;
        } else if (!proxying && fullWindow && nowUs - entry->changedUs >= kAutoHoldUs &&
                   servedRate(monitor.dayTotals(link), directionOf(monitor, link.prefix), rate, frames) &&
                   rate >= kAutoRecoveredRate) {
          verdict = Verdict::Recovered;
        }
      }
    } else if ((flags & (kChoices | kCooling)) == 0 && fullWindow) {
      const Advice* toValve = adviceFor(advice, adviceCount, AdviceKind::ProxyToValve, link.prefix);
      const Advice* toBridge = adviceFor(advice, adviceCount, AdviceKind::ProxyToBridge, link.prefix);
      const Advice* found = toValve != nullptr ? toValve : toBridge;
      if (found != nullptr) {
        verdict = toValve != nullptr ? Verdict::AddToValve : Verdict::AddToBridge;
        rate = found->value;
        frames = found->total;
      }
    }

    if (verdict == Verdict::None) {
      continue;
    }
    if (entry == nullptr) {
      entry = entryFor(link.prefix, nowUs);
      if (entry == nullptr) {
        continue;  // The table is full of choices to keep.
      }
    }
    counted[entry - entries_] = true;
    if (entry->pending == verdict) {
      if (entry->streak < UINT8_MAX) {
        entry->streak++;
      }
    } else {
      entry->pending = verdict;
      entry->streak = 1;
    }
    const bool adds = verdict == Verdict::AddToValve || verdict == Verdict::AddToBridge;
    if (entry->streak < kAutoStreak || (adds && !roomToAdd)) {
      continue;
    }
    if (chosen == nullptr || rank(verdict) > rank(chosenVerdict) ||
        (rank(verdict) == rank(chosenVerdict) && adds && rate < chosenRate)) {
      chosen = entry;
      chosenVerdict = verdict;
      chosenRate = rate;
      chosenFrames = frames;
    }
  }
  // A verdict that did not hold this time, or a device no longer heard, starts again.
  for (size_t i = 0; i < kAutoEntries; i++) {
    if (!counted[i]) {
      entries_[i].pending = Verdict::None;
      entries_[i].streak = 0;
    }
  }

  // An empty budget goes before all else: the device auto added that spent the most.
  if (duty < kAutoRemoveAtDuty) {
    dutyStreak_ = 0;
  } else if (dutyStreak_ < UINT8_MAX) {
    dutyStreak_++;
  }
  bool dutyRemoval = false;
  if (dutyStreak_ >= kAutoStreak) {
    uint64_t topUs = 0;
    for (size_t i = 0; i < kMaxDevices; i++) {
      const DeviceLink& link = monitor.devices()[i];
      if (!link.used || !monitor.isProxied(link.prefix) || !autoAdded(link.prefix)) {
        continue;
      }
      // One that spent nothing would free nothing.
      const uint64_t spent = link.airtime.usedUs(nowUs);
      if (spent > topUs) {
        topUs = spent;
        chosen = find(link.prefix);
        dutyRemoval = true;
      }
    }
    if (dutyRemoval) {
      chosenRate = duty;
      chosenFrames = 0;
    }
  }

  if (chosen == nullptr || (changedOnce_ && nowUs - lastChangeUs_ < kAutoChangeGapUs)) {
    return false;
  }

  AutoDecision decision = {};
  std::memcpy(decision.device, chosen->prefix, kPrefixLen);
  decision.rate = chosenRate;
  decision.frames = chosenFrames;
  decision.atUs = nowUs;
  if (dutyRemoval) {
    decision.reason = AutoReason::DutyHigh;
  } else if (chosenVerdict == Verdict::AddToValve) {
    decision.reason = AutoReason::MissesBridge;
  } else if (chosenVerdict == Verdict::AddToBridge) {
    decision.reason = AutoReason::BridgeMisses;
  } else {
    decision.reason = chosenVerdict == Verdict::Unneeded ? AutoReason::Unneeded : AutoReason::Recovered;
  }
  decision.added = decision.reason == AutoReason::MissesBridge || decision.reason == AutoReason::BridgeMisses;
  if (decision.added) {
    decision.direction =
        decision.reason == AutoReason::MissesBridge ? ProxyDirection::ToValve : ProxyDirection::ToBridge;
    if (!monitor.setProxied(chosen->prefix, true, decision.direction)) {
      return false;
    }
    chosen->flags = kAdded | directionBits(decision.direction);
  } else {
    decision.direction = directionOf(monitor, chosen->prefix);
    monitor.setProxied(chosen->prefix, false);
    chosen->flags = decision.reason == AutoReason::Unneeded ? kRejected : kCooling;
  }
  chosen->changedUs = nowUs;
  chosen->pending = Verdict::None;
  chosen->streak = 0;
  if (dutyRemoval) {
    dutyStreak_ = 0;
  }
  changedOnce_ = true;
  lastChangeUs_ = nowUs;
  record(decision);
  out = decision;
  return true;
}

void AutoProxy::record(const AutoDecision& decision) {
  log_[logNext_] = decision;
  logNext_ = (logNext_ + 1) % kAutoLogSize;
  if (logCount_ < kAutoLogSize) {
    logCount_++;
  }
}

const AutoDecision& AutoProxy::log(size_t index) const {
  return log_[(logNext_ + kAutoLogSize - 1 - index) % kAutoLogSize];
}

size_t AutoProxy::save(uint8_t* out) const {
  size_t count = 0;
  for (const Entry& entry : entries_) {
    if (entry.used && ((entry.flags & kStored) != 0 || entry.stamp != 0)) {
      uint8_t* at = out + kAutoHeaderLen + count * kAutoEntryLen;
      std::memcpy(at, entry.prefix, kPrefixLen);
      at[kPrefixLen] = entry.flags & kStored;
      at[kPrefixLen + 1] = static_cast<uint8_t>(entry.stamp);
      at[kPrefixLen + 2] = static_cast<uint8_t>(entry.stamp >> 8);
      count++;
    }
  }
  out[0] = enabled_ ? 1 : 0;
  out[1] = static_cast<uint8_t>(enabledStamp_);
  out[2] = static_cast<uint8_t>(enabledStamp_ >> 8);
  out[3] = static_cast<uint8_t>(count);
  return kAutoHeaderLen + count * kAutoEntryLen;
}

bool AutoProxy::load(const uint8_t* data, size_t length, uint64_t nowUs) {
  if (!wellFormed(data, length)) {
    return false;
  }
  // What only this node knows stays: when auto last changed a device, and which ones it
  // waits to add again.
  Entry before[kAutoEntries];
  std::memcpy(before, entries_, sizeof(before));
  for (Entry& entry : entries_) {
    entry = Entry{};
  }
  for (size_t i = 0; i < data[3]; i++) {
    const uint8_t* at = data + kAutoHeaderLen + i * kAutoEntryLen;
    Entry& entry = entries_[i];
    entry.used = true;
    std::memcpy(entry.prefix, at, kPrefixLen);
    entry.flags = at[kPrefixLen];
    entry.stamp = stampAt(at + kPrefixLen + 1);
    entry.stampedS = static_cast<uint32_t>(nowUs / 1000000ULL);
    entry.changedUs = nowUs;
    seeStamp(entry.stamp);
  }
  for (const Entry& old : before) {
    if (!old.used) {
      continue;
    }
    Entry* entry = find(old.prefix);
    if (entry == nullptr && (old.flags & kCooling) != 0) {
      entry = entryFor(old.prefix, nowUs);
    }
    if (entry != nullptr) {
      entry->changedUs = old.changedUs;
      if ((entry->flags & kChoices) == 0) {
        entry->flags |= old.flags & kCooling;
      }
    }
  }
  enabled_ = (data[0] & 1) != 0;
  enabledStamp_ = stampAt(data + 1);
  seeStamp(enabledStamp_);
  forget();
  return true;
}

bool AutoProxy::merge(const uint8_t* data, size_t length, bool theirsWinTies, uint64_t nowUs, bool& changed) {
  changed = false;
  if (!wellFormed(data, length)) {
    return false;
  }
  // An entry takes the other node's version if the user chose there later, or, at the
  // same choice, if that node has the say. A tie of two choices goes the same way.
  const auto takes = [theirsWinTies](uint16_t theirs, uint16_t mine) {
    return theirs > mine || (theirs == mine && theirsWinTies);
  };
  const bool theirEnabled = (data[0] & 1) != 0;
  const uint16_t theirEnabledStamp = stampAt(data + 1);
  if (takes(theirEnabledStamp, enabledStamp_) && theirEnabled != enabled_) {
    enabled_ = theirEnabled;
    forget();
    changed = true;
  }
  if (theirEnabledStamp > enabledStamp_) {
    enabledStamp_ = theirEnabledStamp;
  }
  seeStamp(theirEnabledStamp);

  bool mentioned[kAutoEntries] = {};
  for (size_t i = 0; i < data[3]; i++) {
    const uint8_t* at = data + kAutoHeaderLen + i * kAutoEntryLen;
    const uint8_t flags = at[kPrefixLen];
    const uint16_t stamp = stampAt(at + kPrefixLen + 1);
    seeStamp(stamp);
    Entry* entry = find(at);
    const uint16_t mine = entry != nullptr ? entry->stamp : 0;
    const uint8_t myFlags = entry != nullptr ? entry->flags & kStored : 0;
    if (entry != nullptr) {
      mentioned[entry - entries_] = true;
    }
    if (!takes(stamp, mine) || (flags == myFlags && stamp == mine)) {
      continue;
    }
    if (entry == nullptr) {
      entry = entryFor(at, nowUs);
      if (entry == nullptr) {
        continue;
      }
      mentioned[entry - entries_] = true;
    }
    if (stamp > mine) {
      stampEntry(*entry, nowUs);  // A choice of the user, new here.
    }
    entry->flags = flags;
    entry->stamp = stamp;
    entry->pending = Verdict::None;
    entry->streak = 0;
    changed = true;
  }
  // What the other node no longer holds, it holds as nothing chosen, nothing decided.
  for (size_t i = 0; i < kAutoEntries; i++) {
    Entry& entry = entries_[i];
    if (entry.used && !mentioned[i] && entry.stamp == 0 && theirsWinTies && (entry.flags & kStored) != 0) {
      entry.flags = 0;
      changed = true;
    }
  }
  return true;
}

const char* proxyControlName(ProxyControl control) {
  switch (control) {
    case ProxyControl::Auto:
      return "auto";
    case ProxyControl::Always:
      return "always";
    case ProxyControl::Never:
      return "never";
  }
  return "auto";
}

const char* autoReasonName(AutoReason reason) {
  switch (reason) {
    case AutoReason::MissesBridge:
      return "misses_bridge";
    case AutoReason::BridgeMisses:
      return "bridge_misses";
    case AutoReason::Unneeded:
      return "unneeded";
    case AutoReason::Recovered:
      return "recovered";
    case AutoReason::DutyHigh:
      return "duty_high";
  }
  return "unknown";
}

const char* proxyDirectionName(ProxyDirection direction) {
  switch (direction) {
    case ProxyDirection::Both:
      return "both";
    case ProxyDirection::ToValve:
      return "downlink";
    case ProxyDirection::ToBridge:
      return "uplink";
  }
  return "both";
}

}  // namespace tadogado
