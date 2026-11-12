"""Write docs/CHANNELS.md from the channel registry (suspkin.app.channels). Usage:
python scripts/generate_channels_doc.py"""
from pathlib import Path

from suspkin.app.channels import channels_markdown

out = Path(__file__).resolve().parents[1] / "docs" / "CHANNELS.md"
out.write_text(channels_markdown(), encoding="utf-8")
print("wrote", out)
