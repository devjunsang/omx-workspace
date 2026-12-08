from pathlib import Path

import omni.usd

scene = Path(__file__).resolve().with_name("omx_dual_table.usdc")
omni.usd.get_context().open_stage(str(scene))
