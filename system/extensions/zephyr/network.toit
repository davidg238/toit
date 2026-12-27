// Copyright (C) 2026 Toitware ApS.
//
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Lesser General Public
// License as published by the Free Software Foundation; version
// 2.1 only.
//
// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// Lesser General Public License for more details.
//
// The license can be found in the file `LICENSE` in the top level
// directory of this repository.

import system.api.network show NetworkService
import system.base.network show NetworkModule NetworkResource NetworkState

import ..shared.network-base

THREAD-ATTACH-TIMEOUT-MS_ ::= 60_000  // As ztoit's boot-time attach was.
THREAD-ROLE-CHILD_ ::= 2  // otDeviceRole: child, router (3) and leader (4) are attached.
WIFI-CONNECT-TIMEOUT-MS_ ::= 30_000  // Association plus DHCP; not tuned.
BLE-CONNECT-TIMEOUT-MS_ ::= 30_000  // The bonded relay finding the advertiser; not tuned.
LTE-REGISTER-TIMEOUT-MS_ ::= 300_000  // The first search with a new SIM took 88 s, later ones under 30 s (ztoit#76).
LINK-THREAD_ ::= 1  // link-kind_.
LINK-WIFI_ ::= 2
LINK-BLE_ ::= 3
LINK-IP_ ::= 4
LINK-LTE_ ::= 5

// lte-state_ (ztoit modules/toit/lte/lte_link.h).
LTE-UP_ ::= 2
LTE-NO-SIM_ ::= 3
LTE-DENIED_ ::= 4
LTE-FAULT_ ::= 5
LTE-RESET-LOOP_ ::= 6

/**
net.open on Zephyr: sockets run in the client process on the VM's own
  primitives (udp_zephyr.cc), so nothing is proxied, as on the host.
The build's link (Thread, WiFi, BLE, LTE or IP, $link-kind_) comes up on the first open
  and goes down after the last close (the stock $NetworkState count). Without
  any in the build, open throws.
*/
class ZephyrNetworkProvider extends NetworkServiceProviderBase:
  state_ ::= NetworkState

  constructor:
    super "system/network/zephyr" --major=0 --minor=2 --tags=[link-name_]

  connect client/int -> List:
    state_.up: link-module_
    try:
      resource := NetworkResource this client state_
      return [resource.serialize-for-rpc, NetworkService.PROXY-NONE, link-name_]
    finally: | is-exception exception |
      if is-exception:
        critical-do: state_.down

link-module_ -> NetworkModule:
  kind := link-kind_
  if kind == LINK-THREAD_: return ThreadModule
  if kind == LINK-WIFI_: return WifiModule
  if kind == LINK-BLE_: return BleModule
  if kind == LINK-IP_: return IpModule
  if kind == LINK-LTE_: return LteModule
  throw "UNSUPPORTED"

class ThreadModule implements NetworkModule:
  attached_ := false

  connect -> none:
    start := Time.monotonic-us
    thread-up_
    deadline := start + THREAD-ATTACH-TIMEOUT-MS_ * 1_000
    while thread-role_ < THREAD-ROLE-CHILD_:
      if Time.monotonic-us > deadline:
        print "thread: attach timed out"
        throw "thread: attach timed out"
      sleep --ms=100
    attached_ = true
    print "thread: up role=$thread-role_ in $((Time.monotonic-us - start) / 1_000) ms"

  disconnect -> none:
    // A failed attach disables Thread rather than leave it retrying.
    detached := thread-down_ (not attached_)
    print "thread: down $(detached ? "detached" : "sed")"

class WifiModule implements NetworkModule:
  connect -> none:
    start := Time.monotonic-us
    wifi-up_
    deadline := start + WIFI-CONNECT-TIMEOUT-MS_ * 1_000
    while not wifi-ready_:
      if Time.monotonic-us > deadline:
        wifi-down_
        print "wifi: connect timed out"
        throw "wifi: connect timed out"
      sleep --ms=100
    print "wifi: up in $((Time.monotonic-us - start) / 1_000) ms"

  disconnect -> none:
    wifi-down_
    print "wifi: down"

/**
Datagrams over Bluetooth LE to a relay (udp_ble.cc). The radio starts with the
  VM, so the bonded relay may already be connected; connect waits for its
  channel. Disconnect leaves the radio and the bond alone.
*/
class BleModule implements NetworkModule:
  connect -> none:
    start := Time.monotonic-us
    deadline := start + BLE-CONNECT-TIMEOUT-MS_ * 1_000
    while not ble-ready_:
      if Time.monotonic-us > deadline:
        print "ble: relay timed out"
        throw "ble: relay timed out"
      sleep --ms=100
    print "ble: relay up in $((Time.monotonic-us - start) / 1_000) ms"

  disconnect -> none:

/**
LTE through the nRF9160's modem. A missing SIM or a modem that does not start fails
  at once. A refused registration does not, as the modem goes on to other networks,
  nor does its reset loop, which ends by itself.
*/
class LteModule implements NetworkModule:
  connect -> none:
    start := Time.monotonic-us
    lte-up_
    deadline := start + LTE-REGISTER-TIMEOUT-MS_ * 1_000
    while true:
      state := lte-state_
      if state == LTE-UP_: break
      if state == LTE-NO-SIM_: fail_ "lte: no usable SIM"
      if state == LTE-FAULT_: fail_ "lte: modem fault"
      if Time.monotonic-us > deadline:
        if state == LTE-DENIED_: fail_ "lte: registration denied"
        if state == LTE-RESET-LOOP_: fail_ "lte: too many resets, the modem joins no network for 30 minutes"
        fail_ "lte: no network found"
      sleep --ms=100
    print "lte: up in $((Time.monotonic-us - start) / 1_000) ms"

  // The state count calls disconnect after a failed connect.
  fail_ message/string -> none:
    print message
    throw message

  disconnect -> none:
    lte-down_
    print "lte: down"

/**
An IP interface Zephyr brings up itself (loopback, Ethernet: the QEMU test
  runs, ztoit#61): open and close leave it alone.
*/
class IpModule implements NetworkModule:
  connect -> none:

  disconnect -> none:

link-name_ -> string:
  kind := link-kind_
  if kind == LINK-WIFI_: return "wifi"
  if kind == LINK-BLE_: return "ble"
  if kind == LINK-IP_: return "ip"
  if kind == LINK-LTE_: return "lte"
  return "thread"

link-kind_ -> int:
  #primitive.ztoit.link-kind

lte-up_ -> none:
  #primitive.ztoit.lte-up

lte-state_ -> int:
  #primitive.ztoit.lte-state

lte-down_ -> none:
  #primitive.ztoit.lte-down

ble-ready_ -> bool:
  #primitive.ztoit.ble-ready

wifi-up_ -> none:
  #primitive.ztoit.wifi-up

wifi-ready_ -> bool:
  #primitive.ztoit.wifi-ready

wifi-down_ -> none:
  #primitive.ztoit.wifi-down

thread-up_ -> none:
  #primitive.ztoit.thread-up

thread-role_ -> int:
  #primitive.ztoit.thread-role

thread-down_ disable/bool -> bool:
  #primitive.ztoit.thread-down
