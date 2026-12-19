# SpaceWire VVC for UVVM

A UVVM verification component for one SpaceWire link endpoint (ECSS-E-ST-50-12C,
link layer: Data/Strobe encoding, startup handshake, flow control, packets).
The VVC is the far end of the DUT's SpaceWire link: it brings the link up, keeps it
alive, and lets the test sequencer send, receive and check packets.

## Structure

The code is in three layers. Each layer only uses the one below it.

```
 Test sequencer
   spw_transmit / spw_receive / spw_expect          vvc_methods_pkg.vhd
        |
 VVC (spw_vvc.vhd)
   spw_tx_vvc  (TX channel executor)                 spw_tx_vvc.vhd
   spw_rx_vvc  (RX channel executor)                 spw_rx_vvc.vhd
   p_link_tx / p_link_rx (always running)
        |
 Link layer (spw_link_pkg.vhd)
   t_spw_link: startup state machine, credits, TX queue, RX buffer
   spw_link_tx / spw_link_rx: background processes that own the wires
        |
 BFM (spw_bfm_pkg.vhd)
   spw_send_bit/character/token, spw_sample_bit, spw_decode_bit, spw_read_token
        |
 Data/Strobe wires
```

Why a link layer between BFM and VVC? A SpaceWire link must send NULLs and FCTs
all the time, also when the sequencer is not asking for anything. That cannot be
done by a BFM procedure that only runs while it is called, so `spw_vvc` runs two
background processes (`spw_link_tx`, `spw_link_rx`) for the whole simulation. The
TX and RX executors only put packets into, and take packets out of, the shared
`t_spw_link` object.

| File | Contents |
|---|---|
| `src/spw_bfm_pkg.vhd` | Types, Data/Strobe encoding, parity, character and token decoding. |
| `src/spw_link_pkg.vhd` | Link configuration/status, `t_spw_link`, the two background processes, blocking helpers. |
| `src/spw_link_instance_pkg.vhd` | Lets one `spw_vvc` share its `link` with its two leaf VVCs. |
| `src/transaction_pkg.vhd` | Operations, `t_spw_packet` (data + length + terminator), transaction info. |
| `src/vvc_cmd_pkg.vhd` | Command record and `t_vvc_result`. |
| `src/vvc_methods_pkg.vhd` | VVC configuration and the sequencer commands. |
| `src/vvc_sb_pkg.vhd` | Packet scoreboard (`spw_vvc_sb`). |
| `src/spw_vvc.vhd`, `spw_tx_vvc.vhd`, `spw_rx_vvc.vhd` | The VVC entities. |

## Using the VVC

Instantiate one `spw_vvc` per link in the test harness:

```vhdl
i1_spw_vvc : entity vip_spw.spw_vvc
  generic map (
    GC_INSTANCE_IDX    => 1,
    GC_SPW_LINK_CONFIG => C_SPW_LINK_CONFIG_DEFAULT  -- see table below
  )
  port map (
    data_in    => dut_spw_do,  strobe_in  => dut_spw_so,
    data_out   => dut_spw_di,  strobe_out => dut_spw_si
  );
```

The link starts by itself at time 0. Commands from the sequencer
(`context vip_spw.vvc_context;`):

```vhdl
-- Send a packet. Completes when the last character has left the VVC.
spw_transmit(SPW_VVCT, 1, (x"12", x"34", x"56"), "Send three bytes");
spw_transmit(SPW_VVCT, 1, (x"01", x"02"), "Send with EEP", termination => SPW_EEP);

-- Receive and compare in the VVC (alert on any difference or timeout)
spw_expect(SPW_VVCT, 1, (x"12", x"34", x"56"), "Expect three bytes", timeout => 100 us);

-- Receive and check in the scoreboard
spw_vvc_sb.add_expected(1, to_spw_packet((x"AA", x"BB"), SPW_EOP));
spw_receive(SPW_VVCT, 1, TO_SB, "Packet to scoreboard");

-- Receive and inspect the result yourself
spw_receive(SPW_VVCT, 1, "Receive", timeout => 10 us);
v_idx := get_last_received_cmd_idx(SPW_VVCT, 1, RX);
await_completion(SPW_VVCT, 1, RX, 20 us);
fetch_result(SPW_VVCT, 1, RX, v_idx, v_result, "Fetch");  -- v_result.packet, v_result.success
```

TX and RX are separate channels with separate queues, so a transmit and a receive
run at the same time (full duplex). Packets queued before the link is up are sent
once it reaches Run.

### Link control and status

Link control commands are queued on the TX channel, so they run in order with
transmits:

```vhdl
spw_link_stop(SPW_VVCT, 1, "Stop");            -- TX goes quiet, queued data dropped
shared_spw_vvc_config(TX, 1).bfm_config.run_bit_time := 50 ns;
spw_link_start(SPW_VVCT, 1, "Restart");        -- uses the TX channel's bfm_config
spw_set_bit_time(SPW_VVCT, 1, 40 ns, "25 Mbit/s while running");
```

The sequencer can read the link status at any time (it is at most one
`poll_interval` old), and wait for a phase:

```vhdl
spw_await_link_phase(1, SPW_LINK_RUN, 100 us, "Link up");
v_status := spw_get_link_status(1);   -- t_spw_link_status
check_value(v_status.errors, 0, ERROR, "No link errors");
-- also: phase, last_error, tx_credit, rx_credit, tx_packets, rx_packets, ...
```

In the waveform viewer, `spw_vvc/link_phase` shows the link phase.

### Link configuration (`t_spw_link_config`)

| Field | Default | Meaning |
|---|---|---|
| `run_bit_time` | 100 ns | TX bit period in Run. Startup is always 100 ns (10 Mbit/s). |
| `disconnect_timeout` | 850 ns | Max silence on RX once traffic has started. |
| `startup_timeout` | 12.8 us | Deadline for each handshake stage (Started, Connecting). |
| `reset_time` | 6.4 us | Quiet time after TX has stopped (ErrorReset). |
| `wait_time` | 12.8 us | Settling time before starting (ErrorWait). |
| `poll_interval` | 10 ns | Resolution of the background processes. |
| `rx_capacity` | 256 | RX buffer size in N-Chars. Credit given to the peer never exceeds free space. |
| `auto_reconnect` | true | Restart the handshake after a link error. |
| `error_severity` | ERROR | Alert level for detected link errors. |

### Link errors

A detected link error raises an alert at `error_severity`, is recorded in the status
(`errors`, `last_error`), and the link goes through ErrorReset and reconnects
(if `auto_reconnect`). `t_spw_link_error`:

| Value | Meaning |
|---|---|
| `SPW_DISCONNECT` | No Data/Strobe transition for `disconnect_timeout` (ECSS 5.4.8) |
| `SPW_PARITY_ERROR` | Parity not odd (5.4.7) |
| `SPW_ESCAPE_ERROR` | ESC followed by ESC, EOP or EEP (5.4.9) |
| `SPW_CREDIT_ERROR` | N-Char without credit, or FCT giving more than 56 credits (5.5.5) |
| `SPW_STARTUP_TIMEOUT` | No NULL/FCT within 12.8 us in Started/Connecting (5.5.7) |
| `SPW_UNEXPECTED_CHAR` | FCT, N-Char or broadcast code in a state where it is not allowed (5.5.7) |
| `SPW_DS_ERROR` | Data and Strobe changed together, or not '0'/'1' |
| `SPW_BUFFER_OVERFLOW` | RX buffer full (only if the peer ignores credit) |

The first four are the ECSS error flags; the rest are the other reasons ECSS gives
for going to ErrorReset, named so a test can tell them apart.

Packets and link errors (ECSS 5.5.8.4): if the link leaves Run (error or
`spw_link_stop`) while a packet is half received, the receiver ends it with EEP, so
`spw_receive` returns the bytes so far with `termination = SPW_EEP`. Packets already
received stay in the buffer. `spw_link_start` empties both buffers (like a port reset).

A `spw_receive`/`spw_expect` that times out in the middle of a packet is not a link
error: it returns the bytes so far with `success = false`, and the rest of that packet
is dropped so the next receive starts at a packet boundary.

Note: when a peer stops, it drives Strobe and then Data low (ECSS 5.4.4d). These are
valid Data/Strobe transitions, so the receiver reads one or two extra bits. If they
complete a character header, a parity error is detected before the disconnect
timeout. ECSS treats both the same way (go to ErrorReset) and does not say which to
report. Against SpaceWire Light, disabling the DUT gives a parity error at 10 Mbit/s
and a disconnect at 25 Mbit/s, depending on where in the character it stops.

## Tests

```bash
bash spacewire/script/run_tests.sh          # all
bash spacewire/script/run_tests.sh vvc dut  # selected
bash spacewire/script/run_tests.sh -v dut   # show the UVVM log in the terminal
```

Requires NVC. Logs, transcripts and waveforms go to `spacewire/sim/regression/`.

| Testbench | What it checks |
|---|---|
| `tb/spw_bfm_tb.vhd` | Wire encoding against an independent bit list (100 and 40 ns), token decoding with back-to-back packets, rejection of parity/ESC/Data-Strobe/timeout errors. |
| `tb/spw_vvc_tb.vhd` | Two VVCs back to back at different rates: startup, full duplex, EEP, empty and 255-byte packets, scoreboard, flow control into an 8-entry buffer, receive timeout, link status, stop/restart (startup measured at 10 Mbit/s on the wire), bit rate change while running, and that `spw_expect` reports wrong data/terminator/missing packet. |
| `tb/spw_vvc_dut_tb.vhd` + `_th` | Against SpaceWire Light at 10 and 25 Mbit/s: startup, flow control both ways, EEP/empty packets, oversized packet, bit rate change, disconnect and reconnect, stop and restart from the VVC. Structured like `bitvis_vip_uart/tb/uvvm_demo_tb.vhd`. |
| `tb/spw_link_fault_tb.vhd` | One case per run: a hand-written peer sends invalid traffic with the BFM procedures, and the link must detect and classify the error (or, for a broadcast code and a receive timeout, must not). |

## Scope and simplifications

Robustness testing is supported, but the VVC does not inject faults itself:
- The VVC detects and classifies every ECSS link error, reports it at a configurable
  alert level and recovers, so a test can check how a DUT's faults are handled.
- Link control (`spw_link_stop`/`start`, `spw_set_bit_time`) and link status let a
  test create and observe disconnects, restarts and rate changes.
- Invalid traffic can be built from the BFM procedures (`spw_send_bit`,
  `spw_send_character`, `spw_send_token`), as `tb/spw_link_fault_tb.vhd` does.

Deliberate simplifications compared with ECSS-E-ST-50-12C:
- Time-codes (broadcast codes) are not sent. Received ones are decoded and ignored.
- No Ready state, LinkStart or AutoStart: the link starts by itself (as if LinkStart
  were always set) and is stopped with `spw_link_stop` (LinkDisabled).
- A packet is at most 255 bytes (`C_SPW_VVC_MAX_PACKET_LENGTH`); ECSS has no limit.
- On a link error the whole TX queue is dropped. ECSS drops only the rest of the packet
  being sent, but the VVC never has more than that packet in the queue.
- No network layer (addresses, routing).
