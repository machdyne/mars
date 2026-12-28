# Changelog

## 0.2.0

- **Signal integrity:**
  - 2D field solver (`mars si`), using the board's stackup;
  - delay-based length groups (`tolerance_ps`), with layer velocity, via
    delay and package pin delays (Vivado CSV or a plain `pin,delay_ps` file);
  - crosstalk estimate at the receiver;
  - return-path checks: plane voids, split crossings, layer changes without a
    return via or capacitor.
- **Spacing rules** between classes and between length groups (`[[spacing]]`,
  `split_groups`), and a meander leg gap (`meander_gap`).
- **`mars tune`:** length and delay matching on any routed board. Pairs stay
  coupled with concentric meanders.
- **`mars stitch`:** return vias and decoupling capacitors next to layer changes.
- **Length groups** can reference a net that the job does not route.
- **The core** keeps the best routing state, names objects in conflict, and
  skips objects that cannot be routed.

## 0.1.0

- First release: negotiated grid router, coupled pairs with concentric arcs,
  accordion length matching, arc-finished corners, `mars check`.
