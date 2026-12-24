// Copyright (C) 2026 Toit contributors.
// Use of this source code is governed by an MIT-style license that can be found
// in the LICENSE file.

import expect show *
import serial

import ..src.bno055

class FakeSensor extends serial.Registers implements serial.Device:
  values_/Map

  constructor .values_:

  registers -> serial.Registers: return this
  read amount/int -> ByteArray: throw "UNIMPLEMENTED"
  write bytes/ByteArray -> none: throw "UNIMPLEMENTED"

  read-bytes register/int count/int -> ByteArray:
    return ByteArray count: values_.get (register + it) --if-absent=: 0

  write-bytes register/int data/ByteArray -> none:
    // Do nothing.

main:
  // 21, -4, and -48 microtesla, with 16 LSB per microtesla.
  driver := Driver (FakeSensor {
    0x00: 0xa0,
    0x0e: 0x50, 0x0f: 0x01,
    0x10: 0xc0, 0x11: 0xff,
    0x12: 0x00, 0x13: 0xfd,
  })
  expect-list-equals [0.21, -0.04, -0.48] driver.read-magnetometer
