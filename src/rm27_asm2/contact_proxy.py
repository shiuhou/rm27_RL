"""Build and identify the isolated ASM2 collision proxy for S4 preparation."""

from __future__ import annotations

from pathlib import Path
import xml.etree.ElementTree as ET

from .asset import ROOT, digest, read_json
from .contact_environment import AirframeModel
from .flight import load_profile
from .proxy import PROXY, load_proxy


def proxy_summary() -> dict:
    manifest = load_proxy()
    counts = {}
    for entry in manifest["entries"]:
        counts[entry["group"]] = counts.get(entry["group"], 0) + 1
    return {
        "manifest_sha256": digest(PROXY),
        "entry_count": len(manifest["entries"]),
        "group_counts": counts,
        "training_allowed": manifest["training_allowed"],
        "source_pins": dict(manifest["source_pins"]),
    }


def build_proxy_mjcf(output: Path) -> Path:
    """Create a standalone MuJoCo source with proxy body hulls and legal patches."""
    manifest = load_proxy()
    source = ROOT / "assets/asm2/source/mujoco/model.xml"
    root = ET.parse(source).getroot()
    asset = root.find("asset")
    body = root.find("worldbody/body[@name='drone']")
    if asset is None or body is None:
        raise ValueError("ASM2 source MJCF is missing asset or drone body")
    for child in list(asset):
        if child.tag == "mesh":
            asset.remove(child)
    for child in list(body):
        if child.tag == "geom":
            body.remove(child)
    for entry in manifest["entries"]:
        name = entry["name"]
        mesh_file = (PROXY.parent / entry["mesh"]).resolve()
        ET.SubElement(asset, "mesh", name=name, file=str(mesh_file))
        ET.SubElement(body, "geom", name=name, type="mesh", mesh=name, group="3",
                      friction=".6 .005 .0001", margin="0", gap="0")
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(ET.tostring(root, encoding="unicode"))
    return output


def proxy_airframe(output: Path) -> AirframeModel:
    return load_proxy_airframe(build_proxy_mjcf(output))


def load_proxy_airframe(model_path: Path) -> AirframeModel:
    manifest = load_proxy()
    groups = {entry["name"]: entry["group"] for entry in manifest["entries"]}
    return AirframeModel("rm27_asm2_proxy_3521_entries_v1", load_profile(), model_path, groups,
                         contact_reference_body_m=[0., 0., -.01986282], source_pins={})


__all__ = ["build_proxy_mjcf", "proxy_airframe", "proxy_summary"]
