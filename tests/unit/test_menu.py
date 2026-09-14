import pytest

from workshop.menu import Menu, booth_scene
from workshop.scenes import SCENES


def test_menu_lists_scenes_clutter_variants_then_the_booth():
    menu = Menu()
    scene_entries = [e for e in menu.entries if e.kind == "scene" and not e.clutter]
    assert [e.id for e in scene_entries] == [scene.id for scene in SCENES]
    clutter_entries = [e for e in menu.entries if e.kind == "scene" and e.clutter]
    assert [e.id for e in clutter_entries] == [s.id for s in SCENES if s.clutter is not None]
    booth = menu.entries[-1]
    assert booth.kind == "booth"
    assert booth.manifest is booth_scene(SCENES)
    assert menu.selected.id == "001"


def test_navigation_wraps_around_both_ends():
    menu = Menu()
    menu.move(-1)
    assert menu.selected.kind == "booth"
    menu.move(1)
    assert menu.selected.id == "001"
    menu.move(len(menu.entries) + 1)
    assert menu.index == 1 % len(menu.entries)


def test_booth_inspects_the_largest_catalog():
    booth = next(entry for entry in Menu().entries if entry.kind == "booth")
    assert booth.manifest is max(SCENES, key=lambda scene: len(scene.tools))
    assert "rotate" in booth.blurb


def test_invalid_selection_keeps_the_cursor():
    menu = Menu()
    menu.move(1)
    before = menu.index
    for bad in (-1, len(menu.entries), 1.0, "0", None, True):
        assert not menu.select(bad)
        assert menu.index == before
    assert not menu.select_id("999")
    assert menu.index == before
    assert menu.select_id("001")
    assert menu.selected.id == "001"


def test_select_id_prefers_the_plain_scene_over_its_clutter_variant():
    menu = Menu()
    assert menu.select_id("002")
    assert not menu.selected.clutter


def test_menu_requires_at_least_one_scene():
    with pytest.raises(ValueError):
        Menu(())
