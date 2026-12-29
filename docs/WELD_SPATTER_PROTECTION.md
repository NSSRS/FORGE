# Welding spatter protection backlog — SPATTER-01

Queued behind RECOVERY-02. Design against the current CAD overlay and the final
50 mm electronics assembly once mated. No purchase or hardware trial was made.

The December 29 model identifies MC02/ENCOS boards, ESP32, distribution boards,
two 74 x 74 converters, the printed platform/supports, existing NUC equipment,
carbon structure and exposed arm/motor wiring. Wiring/connectors and the actual
damage condition are not completely represented in CAD.

| Area | Proposed prototype / Taobao search keywords | Selection and fit questions |
| --- | --- | --- |
| Moving cables and hoses | Silicone-coated glass-fibre welding sleeve: `硅胶玻璃纤维防火套管 焊接防飞溅`; removable `搭扣式防火套管 魔术贴 焊接电缆保护套` | Measure bundle diameter and bend radius through all recovery poses; choose weld-spatter rating, closure overlap and connector exit protection. A sleeve's heat rating alone does not establish electrical insulation. |
| Carbon tubes and exposed printed parts | Removable silica/silicone fabric wraps: `高硅氧焊接防火布 防飞溅`; `硅胶涂层玻纤布 焊接防护罩` | Stand off from the protected part, overlap seams away from spatter, and avoid pockets that collect hot metal upside down. Do not assume a blanket makes PLA or carbon-resin laminates heat tolerant. |
| Motor housings and wrist | Fitted removable welding covers: `焊接机器人防护服 防飞溅 电机防护罩` | Preserve cooling and all joint/cable travel. Avoid thick blanket insulation directly on motor heat-rejection surfaces; inspect temperature with the cover installed. |
| Electronics deck | Formed removable spatter roof and side baffles: `不锈钢折弯防护罩 定制`; insulating stand-offs/barriers: `G10 FR4 绝缘板 阻燃` | Provide an air gap, protected ventilation and service access. Keep conductive shields clear of terminals and use a reviewed bonding/insulation scheme. FR4 is an inner barrier, not the exposed sacrificial weld shield. |
| Cable exits and terminations | `耐高温硅胶护线圈`; `阻燃电缆接头 格兰头`; `接线端子绝缘防护罩` | Match cable size and temperature/exposure ratings, provide strain relief, and keep conductive particles out of connectors. |

Treat these as search terms for samples, not verified Taobao listings. Ask for
material composition, continuous temperature, short-duration spatter test data,
electrical rating where needed, thickness, seams/closure construction and a
sample. Measure the actual bundle before choosing bore size or quantity.
Avoid ordinary PET braid, generic plastic corrugated hose or an unspecified
"fireproof" cloth as the primary direct-spatter barrier.

Manufacturer examples supporting the material classes:
[HellermannTyton WS40](https://www.hellermanntyton.com/ae/products/open-woven-sleeves/ws40/170-04101)
describes detachable silicone-coated glass-fibre protection for welding sparks
and slag. [Roboworld welding covers](https://roboworld.com/robosuit/applications/welding/)
describes fitted robot covers and the need to account for heat and full motion.
These examples establish product categories, not equivalence of a marketplace item.

The detailed design should separate three jobs: deflect hot particles, keep
conductive debris out of live circuitry, and retain cooling. A cloth cover alone
does not establish all three. The older local CAD status mentions an unresolved
NUC/Buck smoke event; its cause is not established and must not be attributed to
welding spatter or considered repaired by these covers.
