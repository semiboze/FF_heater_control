# OTA maintenance design (not implemented)

- Parent and child normally use encrypted ESP-NOW channel 1; child sleeps between reports. Do not enable an access point in normal operation.
- Parent: existing huge_app.csv has no two OTA slots. Select OTA partition layout only after measuring binary sizes and real flash size. First migration needs USB; preserve NVS keys/config, verify partition layout and recovery.
- Child: inspect actual board, default partition layout and binary size before migration. Use authenticated encrypted ESP-NOW request queued only while heater is stopped; child acknowledges on next scheduled wake, opens temporary channel-1 WPA2 AP, suspends sleep only in maintenance mode. Never embed a shared default password in repository.
- Parent: require explicit maintenance request, verified physical shutdown/cooldown, no pending start or output pulse. Latch maintenance, reject ON/automatic start commands; keep STOP effective until reboot. Child maintenance must likewise block parent start until normal fresh readings recover.
- AP timeout 10 minutes without an active upload; bounded transfer timeout and recovery if upload aborts. Verify signed or authenticated firmware, target identity, partition fit and power stability. Do not interrupt cooling or allow updates during combustion.
- Prefer browser upload of locally built firmware.bin over a permanently reachable service; test disconnected laptop direct AP, authentication, wrong image, interruption, timeout, reboot, NVS preservation and encrypted ESP-NOW recovery. First verify using disconnected heater outputs.
- Web UI maintenance controls and firmware version must ship with the matching parent/child protocol. Keep main unchanged until these tests pass.
