// Auto proxy: the node keeps the list of proxied devices itself, from the advice.
//
// Off unless the user turns it on. It changes the list only, never the mode: proxy mode,
// which makes the node transmit, stays the user's switch. It is slow on purpose. A
// verdict must hold for kAutoStreak evaluations in a row, kAutoEvalUs apart, over a
// window of at least kAutoMinWindowUs, and the list changes at most once in
// kAutoChangeGapUs.
//
//   Add a device the bridge misses, or that misses the bridge (ProxyToBridge,
//   ProxyToValve), in that one direction. Not while the duty budget is above
//   kAutoAddBelowDuty, and not beyond kMaxProxied.
//   Remove a device it added
//   - if the valve node finds it often answered the bridge itself (ProxyUnneeded). Auto
//     then leaves it off until the user hands it back;
//   - if, in monitor mode, its link is good again, kAutoHoldUs after it was added;
//   - if the duty budget runs out (DutyHigh at Act): the one that spent the most.
//   A device auto removed for the last two reasons stays off for kAutoCooldownUs.
//
// The user's choice for a device always wins: always proxied, never proxied, or left to
// auto. A device the user put on the list before there was a choice counts as always.
//
// In a pair both nodes keep the same table, and send it to each other. Each choice of the
// user carries a stamp, one higher than any the node has seen, so the newer choice wins on
// both nodes, whichever datagram arrives first. What auto decided is the deciding node's:
// the other node takes it, and the deciding node keeps its own. The list of proxied
// devices follows the table (reconcile), so a list from the other node cannot undo either.
//
// All storage is fixed in size, so this runs in the radio task without the heap.
#pragma once

#include <cstddef>
#include <cstdint>

#include "link_monitor.h"
#include "proxy_engine.h"

namespace tadogado {

constexpr uint64_t kAutoEvalUs = 600ULL * 1000000ULL;
constexpr uint8_t kAutoStreak = 3;
constexpr uint64_t kAutoMinWindowUs = 2 * 3600ULL * 1000000ULL;
constexpr uint64_t kAutoChangeGapUs = 1800ULL * 1000000ULL;
constexpr uint64_t kAutoHoldUs = 6 * 3600ULL * 1000000ULL;
constexpr uint64_t kAutoCooldownUs = 24 * 3600ULL * 1000000ULL;
constexpr float kAutoAddBelowDuty = 0.7f;
constexpr float kAutoRecoveredRate = 0.9f;
// Room for every proxied device and a dozen more choices, in one signed pair datagram.
constexpr size_t kAutoEntries = 28;
constexpr size_t kAutoLogSize = 8;
// A choice the user took back keeps its stamp this long, so the other node hears of it,
// and then makes way when the table is full.
constexpr uint64_t kAutoStampKeepUs = 600ULL * 1000000ULL;
// enabled (and, to the other node, kAutoSenderDecides), its stamp (2), count, then per
// device: prefix, flags and stamp (2). In flash and to the other node.
constexpr uint8_t kAutoSenderDecides = 2;
constexpr size_t kAutoHeaderLen = 4;
constexpr size_t kAutoEntryLen = kPrefixLen + 3;
constexpr size_t kAutoStateMax = kAutoHeaderLen + kAutoEntries * kAutoEntryLen;

// What the user chose for a device.
enum class ProxyControl : uint8_t {
  Auto,    // Auto decides. Off the list unless auto added it.
  Always,  // On the list, as the user set it. Auto never removes it.
  Never,   // Off the list. Auto never adds it.
};

enum class AutoReason : uint8_t {
  MissesBridge,  // Added toward the valve. rate: downlink ACK rate, frames: downlinks.
  BridgeMisses,  // Added toward the bridge. rate: uplink ACK rate, frames: uplinks.
  Unneeded,      // Removed. rate: share it had already answered, frames: handed to it.
  Recovered,     // Removed. rate: ACK rate in monitor mode, frames: its frames.
  DutyHigh,      // Removed. rate: share of the budget used, frames: 0.
};

struct AutoDecision {
  uint8_t device[kPrefixLen];
  bool added;
  AutoReason reason;
  ProxyDirection direction;
  float rate;
  uint32_t frames;
  uint64_t atUs;
};

class AutoProxy {
 public:
  bool enabled() const { return enabled_; }
  // The user's switch. Turning it off keeps the list as it is.
  void setEnabled(bool enabled);

  ProxyControl control(const LinkMonitor& monitor, const uint8_t* prefix) const;
  bool autoAdded(const uint8_t* prefix) const;
  // True if auto removed the device as unneeded, and leaves it off.
  bool rejected(const uint8_t* prefix) const;
  // The user's choice. Changes the list in `monitor` to match: Never takes the device
  // off, Always puts it on in `direction`, and Auto keeps it as it is, now auto's.
  // Returns false, and changes nothing, if the list or this table is full.
  bool setControl(LinkMonitor& monitor, const uint8_t* prefix, ProxyControl control,
                  ProxyDirection direction = ProxyDirection::Both, uint64_t nowUs = 0);
  // The user takes the device off the list, and leaves it to auto. Returns false, and
  // changes nothing, if this table is full.
  bool takeOff(LinkMonitor& monitor, const uint8_t* prefix, uint64_t nowUs = 0);

  // One evaluation, if one is due. `deciding` is false where another node decides, or
  // while it is not known which one does. Returns true if the list in `monitor` changed,
  // and the decision in `out`.
  bool evaluate(LinkMonitor& monitor, const ProxyEngine* engine, bool deciding, uint64_t nowUs, AutoDecision& out);

  // Puts the list in `monitor` in line with the table: a device auto added or the user
  // wants always is on it, in its direction, and any other device in the table is off
  // it. A device the table does not hold is left as it is. Returns true if the list
  // changed.
  bool reconcile(LinkMonitor& monitor) const;

  // The latest decisions, newest first. evaluate() records its own.
  void record(const AutoDecision& decision);
  size_t logCount() const { return logCount_; }
  const AutoDecision& log(size_t index) const;

  // The setting and the choices per device, for flash and for the other node. Returns
  // the length; `out` holds kAutoStateMax.
  size_t save(uint8_t* out) const;
  // Replaces the setting and the choices, from flash. Returns false, and changes
  // nothing, if the data is malformed.
  bool load(const uint8_t* data, size_t length, uint64_t nowUs);
  // Takes in the table of the other node: a newer choice of the user, and, at the same
  // choice, what auto decided there if `theirsWinTies`. Both nodes must agree on which
  // one that is. Returns false, and changes nothing, if the data is malformed; `changed`
  // says whether anything was taken.
  bool merge(const uint8_t* data, size_t length, bool theirsWinTies, uint64_t nowUs, bool& changed);

 private:
  enum class Verdict : uint8_t { None, AddToValve, AddToBridge, Unneeded, Recovered };

  struct Entry {
    bool used;
    uint8_t prefix[kPrefixLen];
    uint8_t flags;
    Verdict pending;
    uint8_t streak;
    uint16_t stamp;     // Of the user's latest choice for the device; 0 for none.
    uint32_t stampedS;  // When it got that stamp, in seconds.
    uint64_t changedUs;
  };

  Entry* find(const uint8_t* prefix);
  const Entry* find(const uint8_t* prefix) const;
  Entry* entryFor(const uint8_t* prefix, uint64_t nowUs);
  void stampEntry(Entry& entry, uint64_t nowUs);
  void forget();
  uint16_t nextStamp();
  void seeStamp(uint16_t stamp);

  bool enabled_ = false;
  uint16_t enabledStamp_ = 0;
  uint16_t clock_ = 0;  // The highest stamp seen.
  Entry entries_[kAutoEntries] = {};
  uint64_t nextEvalUs_ = 0;
  bool changedOnce_ = false;
  uint64_t lastChangeUs_ = 0;
  uint8_t dutyStreak_ = 0;
  AutoDecision log_[kAutoLogSize] = {};
  size_t logNext_ = 0;
  size_t logCount_ = 0;
};

const char* proxyControlName(ProxyControl control);
const char* autoReasonName(AutoReason reason);
const char* proxyDirectionName(ProxyDirection direction);

}  // namespace tadogado
