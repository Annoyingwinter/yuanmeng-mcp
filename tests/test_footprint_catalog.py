"""Vendored KiCad footprints, s-expression parser, and catalog/footprint consistency."""

from __future__ import annotations

import hashlib
import json
from importlib import resources

import pytest

from yuanmeng_mcp.catalog.loader import CatalogRepository
from yuanmeng_mcp.kicad.sexpr import dump_sexpr, parse_sexpr


def _data_root():
    return resources.files("yuanmeng_mcp.catalog").joinpath("data")


def _manifest() -> dict:
    root = _data_root().joinpath("kicad_footprints")
    return json.loads(root.joinpath("MANIFEST.json").read_text(encoding="utf-8"))


def test_parse_sexpr_roundtrip_and_errors() -> None:
    tree = parse_sexpr('(a "b c" (d 1.5))')
    assert tree == ["a", "b c", ["d", "1.5"]]
    assert parse_sexpr(dump_sexpr(tree)) == tree
    tricky = parse_sexpr('(x "q\\"uote" "" (y))')
    assert tricky == ["x", 'q"uote', "", ["y"]]
    assert parse_sexpr(dump_sexpr(tricky)) == tricky
    with pytest.raises(ValueError):
        parse_sexpr("(a (b)")
    with pytest.raises(ValueError):
        parse_sexpr("(a) b")


def test_manifest_hashes_match_vendored_files() -> None:
    manifest = _manifest()
    assert manifest["kicad_library_tag"] == "8.0.9"
    entries = manifest["footprints"]
    assert len(entries) == 21
    root = _data_root().joinpath("kicad_footprints")
    for ref, entry in entries.items():
        data = root.joinpath(entry["path"]).read_bytes()
        assert hashlib.sha256(data).hexdigest() == entry["sha256"], ref


def test_every_component_pin_set_equals_official_named_pads(catalog: CatalogRepository) -> None:
    assert catalog.validate_integrity() == []
    comps = catalog.list_components()
    assert comps
    for comp in comps:
        fp = catalog.get_footprint(comp.kicad_footprint_ref)
        assert fp.named_pad_numbers == {p.pin_num for p in comp.pins}, comp.id
        assert len(fp.named_pad_numbers) == comp.footprint_pad_count, comp.id


def test_multi_pad_pins_are_preserved(catalog: CatalogRepository) -> None:
    esp = catalog.get_footprint("RF_Module:ESP32-S3-WROOM-1")
    assert sum(1 for p in esp.pads if p.number == "41") == 13
    usb = catalog.get_footprint("Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12")
    assert sum(1 for p in usb.pads if p.number == "S1") == 4
    assert len(usb.named_pad_numbers) == 17
    ti = catalog.get_footprint("Package_SO:TI_SO-PowerPAD-8")
    assert sum(1 for p in ti.pads if p.number == "9") == 4


def test_corrected_catalog_refs(catalog: CatalogRepository) -> None:
    assert catalog.get_component("ti_tps56628dda").kicad_footprint_ref == "Package_SO:TI_SO-PowerPAD-8"
    assert catalog.get_component("ti_tps56628dda").package == "SO-8-PowerPAD"
    assert (
        catalog.get_component("conn_xt30pw_m").kicad_footprint_ref
        == "Connector_AMASS:AMASS_XT30PW-M_1x02_P2.50mm_Horizontal"
    )
    assert catalog.get_component("ind_3u3_3a_smd").kicad_footprint_ref == "Inductor_SMD:L_Bourns-SRN4018"


def test_license_file_is_verbatim_kicad_license() -> None:
    manifest = _manifest()
    assert manifest["license_file"] == "LICENSES/KICAD_LIBRARIES_LICENSE.md"
    text = _data_root().joinpath(manifest["license_file"]).read_text(encoding="utf-8")
    assert "CC-BY-SA 4.0" in text
    assert "KiCad" in text


def test_unknown_footprint_ref_raises_keyerror(catalog: CatalogRepository) -> None:
    with pytest.raises(KeyError):
        catalog.get_footprint("Nope:Nothing")
