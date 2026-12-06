What the OSC protocol specification leaves to each device, as the osc-servo answers it.

The OSC protocol specification leaves some figures and choices to each device. The answers the osc-servo holds in code, such as its rates, its TEL limits and the places of the registers the specification names, are in the overview's table "Left to the device". This page states the rest. A figure measured on one servo is given as that, with its chip, the CH32V006, and is not a guarantee.

# SAVE and FACTORY

MGMT SAVE (protocol sec 8.4) needs torque off and is nacked `access` otherwise. It stores two images, each into the older of its two flash slots. The CONFIG image holds CONFIG and PROFILE in one 256-byte flash page. The CALIB image holds CALIB and the position table in four pages. A SAVE therefore erases and programs five pages. Before it stores, SAVE judges a COMMIT still waiting for its verdict. A position table that is then not `LIVE` is cleared to the identity in RAM and stored as the identity, and `pos_lut_state` reads `IDENTITY`. The ack leaves after the second image is written and read back. A store that fails is nacked `hardware`, and an image that was stored before the failure stays stored. A successful SAVE clears the three `status_flags` bits.

MGMT FACTORY (protocol sec 8.5) needs torque off too. It erases both slots of both images, ten pages, then acks and reboots into the app. The servo comes back on its defaults, with `status_flags` bits 1 and 2 set and the position table at the identity. A wipe that fails is nacked `hardware`, and the servo does not reboot.

On the CH32V006 a page erase takes 2.5 ms typical and 3.0 ms at most ([`PAGE_ERASE_US`], [`PAGE_ERASE_MAX_US`]), and a page program 1.5 ms typical and 2.0 ms at most ([`PAGE_PROGRAM_US`], [`PAGE_PROGRAM_MAX_US`]). Measured on one servo, the ack of a SAVE follows the end of its request by 25.7 to 25.9 ms, whether or not a value changed, and the ack of a FACTORY by 30.4 ms. A host that adds 50 ms to its usual timeout for these two covers both.

The chip fetches no instructions while a page is erased or programmed. During the stall:

- no control tick runs, and torque is off. `tick_lost_count` grows by at most 16 for the whole stall.
- the servo sends nothing until its ack.
- the servo does not see a rescue break (protocol sec 8.1).

A power cut between the two images of one SAVE boots the new CONFIG image beside the old CALIB image, and no `status_flags` bit says so. The SAVE never acked, so the host that sent it knows it did not finish.

# Timing on the bus

RESPONSE_DEADLINE (protocol sec 6) is `response_deadline_us` in CONFIG. A servo boots with 1000 us ([`DEFAULT_RESPONSE_DEADLINE_US`](crate::table::config::DEFAULT_RESPONSE_DEADLINE_US)), and a write takes effect at once.

The capacity the servo states is this traffic at 3 M:

- 280 exchanges per second, each a READ of 32 bytes.
- 280 cycles per second, each a GWRITE with HOLD, a COMMIT and a GREAD.

Under this traffic, with its control loop at its heaviest load, the servo answers a READ within the default RESPONSE_DEADLINE, the time of its reply frame and 16 byte-times. The status of the GREAD in each cycle arrives within that time plus the 5 ms readiness lag.

The servo is ready for its chain slot (protocol sec 5) within 5 ms of the end of a GREAD that follows a GWRITE with HOLD and a COMMIT, at the same load. Its readiness lag is therefore inside the 5 ms the specification allows.

The turnaround is the bus's CPU cost stretched by the control loop, which runs above the bus. With the motor at rest, the median PING is answered about 70 us after its end at 1 M and 77 us at 3 M, as measured on a CH32V006.

# Reads that do not tear

A plain READ delivers every field it covers whole (protocol sec 4). In a profile read (protocol sec 4.2) the first span is whole, and a later span is whole in these cases:

- the span is 7 bytes or shorter.
- the span's place in the reply matches its table address modulo 4. Its place is the first span's address plus the bytes of the spans ahead of it.

A longer span whose place and address differ by 2 modulo 4 delivers its 1-byte and 2-byte fields whole, and a 4-byte field can tear. One whose place and address differ by an odd number can tear any field wider than a byte. A slot meets the rule when every span starts at a 4-byte boundary and every span but the last runs a multiple of 4 bytes.

The fields of one read can come from different control ticks. Values that belong to one tick, such as the tick block's, are read through a TEL row (protocol sec 4.4).

# The line

- The servo does not receive its own transmission. The CH32V006's UART in single-wire mode does not echo what it sends.
- The servo samples the line from its main loop, at least once per control tick, and switches to the rescue rate once a low has stood for 300 us by its own clock. Counted from the start of the low, that is between about 350 us and 430 us with an exact clock, inside the band of protocol sec 8.1. A low that starts while the servo transmits counts from the end of its transmission.
- The UID (protocol sec 8.2) is the CH32V006's 96-bit factory ID in its first 12 bytes ([`CHIP_UID_LEN`]), the low byte of its first word first, and 0 in the last four.
- A CAL train (protocol sec 8.3) moves the servo's clock trim by at most 4 trim steps ([`CAL_TRAIN_STEPS_MAX`]), and the total stays within 15 steps of the factory trim either way ([`CAL_TOTAL_STEPS_MAX`]). `trim_steps` holds the total.
- The servo counts frames it drops for a bad CRC in `crc_fail_count` and for bad framing in `framing_drop_count`.

# The bootloader

The servo ships with the [tinyboot](https://github.com/OpenServoCore/tinyboot) bootloader. A host enters it with MGMT REBOOT 1 and the `baud_idx` of the rate the bootloader is to run at (protocol sec 8.5). The `baud_idx` values are those of [`BaudRate`](crate::baud::BaudRate). The servo stores that rate for the bootloader, writing flash only when it changed, acks at its old rate and resets.

The bootloader holds no ID and stays silent until a host selects it by the chip's unique ID. Its traffic does not use the OSC protocol. A servo that runs its app does not take it as frames, and nothing else uses the bus while an update runs.

The host leaves the bootloader by resetting it into the app once the new image is written and verified. A new image boots on trial and confirms itself when it has come up. An image that never confirms falls back to the bootloader once its trials run out, and a servo that falls back on its own comes up at the rate the last REBOOT named. A board with the bootloader alone comes up at 0.5 M. The bootloader refuses an image built for another board. Its repository has the rest.
