#pragma once
// Nonblocking frame assembly. Optional admission callback runs only on a
// complete, checksum-valid MSP_SET_PASSTHROUGH. True means protocol traffic.
bool process_serial(bool (*admit)() = nullptr);
