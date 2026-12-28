# Technical documentation — CSI Observatory 06

## Environment and reproduction

Processing 4.3.4, Java mode, Serial library; Linux with FFmpeg and xwininfo (X11 capture). Two ESP32 boards, ESP-CSI csi_send and csi_recv examples, revision `8633d67152db2808f141cc1595970aa9cf406045`, ESP-IDF 5.5. Receiver port `/dev/ttyACM0`, 921600 baud (adjust PORTA if needed). Power both boards, open the sketch and, if no data arrives, press EN on the receiver. Previously configured devices need not be reflashed. The cause of the initial reception failure was not determined.

The local FABX archive preserves historical sources and configurations but is not a standalone build project. To reconstruct it, obtain the original ESP-CSI revision, use the complete examples and corresponding dependencies, and compare configurations. Standalone application binaries do not include the bootloader or partition table. The installed flash was not verified byte for byte. Third-party reproduction has not yet been tested.

## Implemented mathematics

Each accepted CSI_DATA message contains 384 integers interpreted as 192 Q,I pairs. The parser checks length, finite RSSI, a 0/1 flag and integer conversion. If first_word_invalid=1, pairs 0 and 1 are excluded from analysis. Not all remaining indices are assumed to correspond to valid physical subcarriers.

- Amplitude per pair: A = sqrt(I² + Q²); mean amplitude: sum of amplitudes divided by the number of included pairs.
- Circular phase of the last packet: atan2(sum Q/A, sum I/A), excluding A=0; undefined when the resultant is less than or equal to 10⁻⁶ times the number of nonzero pairs.
- RSSI and amplitude: packet means within the nominal 120 ms window.
- I and Q: pair means of the last packet, not temporal means over the window.
- Difference: current window mean amplitude minus the previous one.
- Variability: mean of per-index population standard deviations of amplitude within the window, sqrt(max(0,E[A²]−E[A]²)).
- Rolling normalization: (v−min)/(max−min), clamped to [0,1], over up to 42 windows (~5 s); uses 0.5 when fewer than three values exist or the range is below 0.0001.

## Six mappings

1. RSSI → horizontal displacement.
2. Amplitude → vertical displacement.
3. I → horizontal (rolling normalization); Q → vertical (illustrative range −80 to 80).
4. Phase → elliptical trajectory, x=1032+190 cos(phase), y=495+150 sin(phase).
5. Amplitude difference → diameter 18–115.
6. Variability → brightness 30–255.

The sphere interpolates 16% of the distance to its target per frame. Mappings do not represent physical coordinates; raw phase does not represent distance. The spectral view shows amplitude by received index, not calibrated frequency identification.

Keys 1–6 or panel click: selection; space: visual pause; R: clear references and trail; V: spectrum; G: start/stop recording; S: PNG. Records are saved in Desktop/FABX_Observatorio_CSI_Registros. Summary CSV nominally every 500 ms; raw CSV per accepted packet. Existing CSV field names and recording paths are retained for compatibility.

## Reference session

CSI_20261227_203250: report of 173.83 s, 10,453 accepted packets and zero rejected. CSV checks: 10,453 raw rows of 387 fields (time, RSSI, flag, 384 integers); all flags=1, raw values between −128 and 127; 342 summary rows of 28 fields; nondecreasing timestamps in both. A total of 4,013,952 raw values were recorded. Rejection counts do not measure radio losses. CSVs have different sampling cadences and do not guarantee exact reconstruction of every window.

Video: 45,665,563 bytes, container duration 174.4 s (ffprobe). FFmpeg returned 255; the file was finalized according to the log, but full decoding was not performed in this check. There is no independent annotation of movement.

Integrity: References/SHA256_PUBLICO.txt records checksums of distributed files. Personal paths in public reports were anonymized. Historical firmware remains in the local archive pending review of redistribution terms.

The English interface is a localization of version 06; a new functional test is required before claiming that this localized build has been validated. The reference video and data document the original Portuguese interface.
