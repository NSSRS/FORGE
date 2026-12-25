# Private manual references

The operator supplied these four files on December 24, 2026 and requested
local private storage only. Original files live in the separate local
`forge_manuals/welding/megmeet/` archive, outside the FORGE checkout. Its
`manifest.json` records byte sizes and SHA-256 checksums. The archive has no
GitHub remote. Do not copy or commit the originals, page images or extracted
full text into this public repository. This index contains locators only.

| Source | Relevant locator | Use |
| --- | --- | --- |
| `1_MEGMEET通信轮询数据ModbusTcp(1).xlsx` | `机器人下发轮询帧` F19/F20; `焊机轮询回复帧` F15/F16 | Outgoing quantities/ranges versus incoming actual-output units |
| `NOVA  EVO焊机 modbus-通讯.docx` | `modbus-tcp通讯配置`; outgoing and incoming protocol tables | Interface setup example and corresponding Modbus map |
| `Artsen Nova Evo系列焊接电源用户手册_V1.0.pdf` | Printed pp.51-52 / PDF pp.61-62; printed pp.60-63 / PDF pp.70-73 | N08/N11 meaning; distinguish analog/DeviceNet curves from installed Modbus encoding |
| `麦格米特Artsen+Evo脉冲气保焊.pdf` | PDF p.4, product parameter table | EVO500HP/HPR physical setpoint ranges, not Modbus coefficients |

The DOCX's example IP/unit are not replacements for the endpoint observed in
[STATUS.md](STATUS.md). Manual procedures describe equipment operation;
they are not authorization for the agent to send commands, alter settings,
or start an arc. Use [LINEARIZATION.md](LINEARIZATION.md) for the implemented
no-arc panel-measurement and conversion workflow.

The DOCX and XLSX were reread on Dec 25 for [ARC_TEST.md](ARC_TEST.md).
DOCX configuration specifies P02=DF, P05=ON and N00=Fne. XLSX outgoing
`机器人下发轮询帧` B2:E3 specifies E01/E02 active=1; incoming
`焊机轮询回复帧` B2:E7 leaves A06/A07 effective values blank, while A01/A03
are active=1. Incoming F15/F16 defines 0.1 V and 1 A. Reserved A28 stays
reserved for this Modbus map. Reviewed source SHA-256 values:

- DOCX: `4a280987bc42d09bd5711e6cf02a8c86487bfda960edd90f68c8701f2a68e26c`
- XLSX: `f3bced3f8a4cd39ec4749eaf1da557fa71ffeb941066808e231a13bf7de84cba`
