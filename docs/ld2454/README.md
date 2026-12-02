# LD2454 controls

`Multi Target Mode` enables multi-target tracking when on and single-target
tracking when off. The component waits for each successful radar ACK before
advancing through enable configuration, set mode and end configuration.
The switch reports the mode acknowledged by the radar, rather than assuming
that transmitting the command succeeded.

An ACK timeout (1.5 seconds per step) or rejection is logged. Failed operations
attempt to leave configuration mode so target reports can resume. Commands
received while another configuration transaction is active are rejected with a
busy warning; retry after that transaction completes.

Protocol reference: `ld2454-通信协议.pdf`, sections 2.2.1–2.2.4 and 2.4.

Regression test: `python tests/test_ld2454_protocol.py` (requires g++).

### Occupancy Areas

`area_1_occupied` / `area_2_occupied` / `area_3_occupied` (`device_class: occupancy`) follow in-boundary targets assigned to each area. See [DIY.md — Occupancy areas](../../DIY.md#solution-3-occupancy-areas).

### Polygon-only software filtering

Position-reporting radars now use only the room polygon for software boundary filtering. Zone Min/Max Distance controls and their persisted globals have been removed from the shared firmware. Legacy `distance_min`/`distance_max` parameters remain accepted for compatibility but no longer affect detection, even with old nonzero values. An empty polygon disables software boundary filtering. Native radar settings and coordinate transforms are unchanged.

### Verified Hardware & Protocol Parameters

Based on the official `ld2454-说明书.pdf` (V1.00) and `ld2454-通信协议.pdf` (V1.00) manuals in this directory (`tests/common/ld2454.yaml` applies `GPIO21` TX -> RX, `GPIO20` RX <- TX, `256000 bps`):

| Parameter | Value | Source / Note |
|---|---|---|
| Operating band | 24 GHz – 24.25 GHz (FMCW, 250 MHz sweep) | Datasheet Table 4 |
| Maximum targets | Up to 3 (`0x0080` single / `0x0090` multi, default single) | Protocol §2.2.3–2.2.4 |
| Maximum range | 8 m (spec table); 6 m in §7 wall-mount 1.5–2 m diagram | Datasheet §2.1, Table 4, §7 |
| Azimuth / Elevation FOV | ±60° (120°) / ±30° (60°) | Datasheet §2.1, Table 4 |
| Refresh rate | 10 Hz | Datasheet Table 4; Protocol PDF |
| UART / Logic level | 256000 bps, 8N1, 3.3 V TTL | Datasheet Table 4; Protocol §1.2.1 |
| Supply | J1 Pin1 5 V (>200 mA), J2 Pin1 3.3 V (Protocol §1.2.1 notes 3.3 V >200 mA); avg ~50 mA | Datasheet Table 1, Table 4; Protocol §1.2.1 |
| Blind zone / Angular res. / Range accuracy | Unknown (not published in official manual) | — |
| Core HA entities | `presence` (`binary_sensor`), `target_frame` (`sensor`, JSON in `cm` / `cm/s`), `target_1..3_x/y/speed`, `zone_polygon` (`text`) | `tests/common/ld2454.yaml` |
