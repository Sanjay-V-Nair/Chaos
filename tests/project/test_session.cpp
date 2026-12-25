#include "project/session.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("session commands undo and replay") {
  chaos::SessionModel m;
  chaos::CommandStack stack;
  REQUIRE(stack.execute(chaos::make_set_subject_height(m, 1.82f)).has_value());
  REQUIRE(m.subject_height_m == 1.82f);
  REQUIRE(stack.undo().has_value());
  REQUIRE(m.subject_height_m == 1.75f);
  REQUIRE(stack.execute(chaos::make_select_subject(m, {3, 1})).has_value());
  REQUIRE(stack.log().back() == "exec\tselect_subject\t3 1");
  REQUIRE(m.subject->frame == 3);
  REQUIRE(stack.undo().has_value());
  REQUIRE_FALSE(m.subject.has_value());
  REQUIRE(stack.redo().has_value());

  chaos::SessionModel fresh;
  auto reg = chaos::make_session_registry(fresh);
  chaos::CommandStack replayed;
  REQUIRE(chaos::CommandStack::replay(stack.log(), reg, replayed).has_value());
  REQUIRE(fresh.subject_height_m == 1.75f);
  REQUIRE(fresh.subject->frame == 3);
  REQUIRE(fresh.subject->index == 1);
}

TEST_CASE("bad session params are invalid_argument") {
  chaos::SessionModel m;
  auto reg = chaos::make_session_registry(m);
  REQUIRE(reg.make("set_subject_height", "abc").error().code == chaos::Errc::invalid_argument);
  REQUIRE(reg.make("set_subject_height", "1.82x").error().code == chaos::Errc::invalid_argument);
  REQUIRE(reg.make("set_subject_height", "3.5").error().code == chaos::Errc::invalid_argument);
  REQUIRE(reg.make("select_subject", "3").error().code == chaos::Errc::invalid_argument);
  REQUIRE(reg.make("select_subject", "3 -1").error().code == chaos::Errc::invalid_argument);
  REQUIRE(reg.make("set_subject_height", "1.9").has_value());
}

TEST_CASE("set_contact round-trips through the command log") {
  chaos::SessionModel m;
  chaos::CommandStack stack;
  REQUIRE(stack.execute(chaos::make_set_contact(m, {chaos::Foot::right, 4, 12, false})).has_value());
  REQUIRE(stack.log().back() == "exec\tset_contact\tR 4 12 0");
  REQUIRE(m.contact_overrides.size() == 1);

  chaos::SessionModel fresh;
  auto reg = chaos::make_session_registry(fresh);
  chaos::CommandStack replayed;
  REQUIRE(chaos::CommandStack::replay(stack.log(), reg, replayed).has_value());
  REQUIRE(fresh.contact_overrides.size() == 1);
  const auto& o = fresh.contact_overrides[0];
  REQUIRE((o.foot == chaos::Foot::right && o.first == 4 && o.last == 12 && !o.planted));

  REQUIRE(stack.undo().has_value());
  REQUIRE(m.contact_overrides.empty());
  REQUIRE(reg.make("set_contact", "L 9 4 1").error().code == chaos::Errc::invalid_argument);
  REQUIRE(reg.make("set_contact", "X 1 2 1").error().code == chaos::Errc::invalid_argument);
  REQUIRE(reg.make("set_contact", "L 1 2 2").error().code == chaos::Errc::invalid_argument);
}

TEST_CASE("set_full_body round-trips through the command log") {
  chaos::SessionModel m;
  chaos::CommandStack stack;
  REQUIRE_FALSE(m.full_body);  // visible-only by default
  REQUIRE(stack.execute(chaos::make_set_full_body(m, true)).has_value());
  REQUIRE(m.full_body);
  REQUIRE(stack.log().back() == "exec\tset_full_body\t1");
  REQUIRE(stack.undo().has_value());
  REQUIRE_FALSE(m.full_body);
  REQUIRE(stack.redo().has_value());
  chaos::SessionModel fresh;
  auto reg = chaos::make_session_registry(fresh);
  chaos::CommandStack replayed;
  REQUIRE(chaos::CommandStack::replay(stack.log(), reg, replayed).has_value());
  REQUIRE(fresh.full_body);
}

TEST_CASE("set_hold_deg round-trips through the command log and rejects out-of-range values") {
  chaos::SessionModel m;
  chaos::CommandStack stack;
  REQUIRE(m.hold_deg == chaos::kHoldDeg);
  REQUIRE(stack.execute(chaos::make_set_hold_deg(m, 8.5f)).has_value());
  REQUIRE(m.hold_deg == 8.5f);
  REQUIRE(stack.log().back() == "exec\tset_hold_deg\t8.5");
  REQUIRE(stack.undo().has_value());
  REQUIRE(m.hold_deg == chaos::kHoldDeg);
  REQUIRE(stack.redo().has_value());
  chaos::SessionModel fresh;
  auto reg = chaos::make_session_registry(fresh);
  chaos::CommandStack replayed;
  REQUIRE(chaos::CommandStack::replay(stack.log(), reg, replayed).has_value());
  REQUIRE(fresh.hold_deg == 8.5f);
  REQUIRE(reg.make("set_hold_deg", "0").has_value());  // 0 turns holding off
  for (const char* p : {"-1", "21", "abc", ""})
    REQUIRE(reg.make("set_hold_deg", p).error().code == chaos::Errc::invalid_argument);
  REQUIRE_FALSE(stack.execute(chaos::make_set_hold_deg(m, 25)).has_value());
}

TEST_CASE("subject boxes: add replaces the same frame, clear undoes, both replay") {
  chaos::SessionModel m;
  chaos::CommandStack stack;
  REQUIRE(stack.execute(chaos::make_add_subject_box(m, {4, {10, 20, 110, 220}})).has_value());
  REQUIRE(stack.execute(chaos::make_add_subject_box(m, {0, {0, 0, 50, 50}})).has_value());
  REQUIRE(stack.execute(chaos::make_add_subject_box(m, {4, {12, 20, 112, 220}})).has_value());
  REQUIRE(m.subject_boxes.size() == 2);
  CHECK(m.subject_boxes[0].frame == 0);  // kept sorted by frame
  CHECK(m.subject_boxes[1].box[0] == 12);
  CHECK(stack.log().back() == "exec\tadd_subject_box\t4 12 20 112 220");
  REQUIRE(stack.execute(chaos::make_clear_subject_boxes(m)).has_value());
  CHECK(m.subject_boxes.empty());
  REQUIRE(stack.undo().has_value());
  CHECK(m.subject_boxes.size() == 2);
  chaos::SessionModel fresh;
  auto reg = chaos::make_session_registry(fresh);
  chaos::CommandStack replayed;
  REQUIRE(chaos::CommandStack::replay(stack.log(), reg, replayed).has_value());
  CHECK(fresh.subject_boxes.size() == 2);
  CHECK(fresh.subject_boxes[1].box[0] == 12);
}

TEST_CASE("box_at interpolates between keyframes and is empty outside them") {
  const std::vector<chaos::SubjectBox> keys{{2, {0, 0, 100, 100}}, {6, {40, 0, 140, 100}}};
  CHECK_FALSE(chaos::box_at(keys, 1).has_value());
  CHECK(chaos::box_at(keys, 2)->at(0) == 0);
  CHECK(chaos::box_at(keys, 4)->at(0) == 20);
  CHECK(chaos::box_at(keys, 6)->at(2) == 140);
  CHECK_FALSE(chaos::box_at(keys, 7).has_value());
  const std::vector<chaos::SubjectBox> one{{3, {1, 2, 3, 4}}};
  CHECK(chaos::box_at(one, 3).has_value());
  CHECK_FALSE(chaos::box_at(one, 4).has_value());
}

TEST_CASE("set_rig and map_bone round-trip through the command log", "[session]") {
  chaos::SessionModel m;
  chaos::CommandStack stack;
  REQUIRE(stack.execute(chaos::make_set_rig(m, "/tmp/my rigs/hero.fbx")).has_value());
  CHECK(stack.log().back() == "exec\tset_rig\t/tmp/my rigs/hero.fbx");
  REQUIRE(stack.execute(chaos::make_map_bone(m, {chaos::LeftHand, "Bip01 L Hand"})).has_value());
  CHECK(stack.log().back() == "exec\tmap_bone\tLeftHand Bip01 L Hand");
  REQUIRE(stack.execute(chaos::make_map_bone(m, {chaos::Head, ""})).has_value());
  CHECK(stack.log().back() == "exec\tmap_bone\tHead -");
  REQUIRE(stack.execute(chaos::make_map_bone(m, {chaos::LeftHand, "Bip01 L Finger0"})).has_value());
  REQUIRE(m.bone_fixes.size() == 2);  // a later fix for the same bone replaces it
  CHECK(m.bone_fixes[0].rig_name == "Bip01 L Finger0");

  chaos::SessionModel fresh;
  auto reg = chaos::make_session_registry(fresh);
  chaos::CommandStack replayed;
  REQUIRE(chaos::CommandStack::replay(stack.log(), reg, replayed).has_value());
  CHECK(fresh.rig_path == "/tmp/my rigs/hero.fbx");
  REQUIRE(fresh.bone_fixes.size() == 2);
  CHECK(fresh.bone_fixes[1].bone == chaos::Head);
  CHECK(fresh.bone_fixes[1].rig_name.empty());

  REQUIRE(stack.undo().has_value());
  CHECK(m.bone_fixes[0].rig_name == "Bip01 L Hand");
  REQUIRE(stack.execute(chaos::make_set_rig(m, "/tmp/other.fbx")).has_value());
  CHECK(m.bone_fixes.empty());  // fixes belong to the old rig
  REQUIRE(stack.undo().has_value());
  CHECK(m.bone_fixes.size() == 2);
  for (const char* p : {"Tail x", "", "LeftHand"}) CHECK(reg.make("map_bone", p).error().code == chaos::Errc::invalid_argument);
}

TEST_CASE("material texture and colour overrides round-trip through the command log", "[session]") {
  chaos::SessionModel m;
  chaos::CommandStack stack;
  REQUIRE(stack.execute(chaos::make_set_rig(m, "/r/hero.fbx")).has_value());
  REQUIRE(stack.execute(chaos::make_set_material_texture(m, "Skin Mat", "/r/Textures/a b.png")).has_value());
  CHECK(stack.log().back() == "exec\tset_material_texture\tSkin Mat\t/r/Textures/a b.png");
  REQUIRE(stack.execute(chaos::make_set_material_color(m, "Skin Mat", {0.5f, 0.25f, 1})).has_value());
  CHECK(stack.log().back() == "exec\tset_material_color\tSkin Mat\t0.5 0.25 1");
  REQUIRE(stack.execute(chaos::make_set_material_texture(m, "Cap", "")).has_value());
  CHECK(stack.log().back() == "exec\tset_material_texture\tCap\t-");
  REQUIRE(m.material_overrides.size() == 2);  // texture and colour of one material share one entry
  CHECK(m.material_overrides[0].texture == "/r/Textures/a b.png");
  CHECK(m.material_overrides[0].color.has_value());
  CHECK(m.material_overrides[1].texture == "");

  chaos::SessionModel fresh;
  auto reg = chaos::make_session_registry(fresh);
  chaos::CommandStack replayed;
  REQUIRE(chaos::CommandStack::replay(stack.log(), reg, replayed).has_value());
  REQUIRE(fresh.material_overrides.size() == 2);
  CHECK(fresh.material_overrides[0].material == "Skin Mat");
  CHECK(fresh.material_overrides[0].color->y == 0.25f);
  CHECK(fresh.material_overrides[1].texture == "");

  REQUIRE(stack.undo().has_value());
  CHECK(m.material_overrides.size() == 1);
  REQUIRE(stack.undo().has_value());
  CHECK_FALSE(m.material_overrides[0].color.has_value());

  REQUIRE(stack.execute(chaos::make_set_rig(m, "/r/other.fbx")).has_value());
  CHECK(m.material_overrides.empty());  // overrides belong to the old rig
  REQUIRE(stack.undo().has_value());
  CHECK(m.material_overrides.size() == 1);

  for (const char* p : {"Skin", "Skin\t", "\t/a.png"})
    CHECK(reg.make("set_material_texture", p).error().code == chaos::Errc::invalid_argument);
  for (const char* p : {"Skin\t1 1", "Skin\t1 1 2", "Skin\t-0.1 0 0", "Skin 1 1 1"})
    CHECK(reg.make("set_material_color", p).error().code == chaos::Errc::invalid_argument);
}

TEST_CASE("material names that cannot be logged are refused", "[session]") {
  chaos::SessionModel m;
  chaos::CommandStack stack;
  CHECK_FALSE(stack.execute(chaos::make_set_material_texture(m, "", "/r/a.png")).has_value());
  CHECK_FALSE(stack.execute(chaos::make_set_material_color(m, "a\tb", {1, 1, 1})).has_value());
  CHECK(stack.log().empty());
  CHECK(m.material_overrides.empty());
}

TEST_CASE("set_refine round-trips through the command log") {
  chaos::SessionModel m;
  chaos::CommandStack stack;
  CHECK_FALSE(m.refine);
  REQUIRE(stack.execute(chaos::make_set_refine(m, true)).has_value());
  CHECK(m.refine);
  CHECK(stack.log().back() == "exec\tset_refine\t1");
  REQUIRE(stack.undo().has_value());
  CHECK_FALSE(m.refine);
  REQUIRE(stack.redo().has_value());
  CHECK(m.refine);
  auto reg = chaos::make_session_registry(m);
  CHECK(reg.make("set_refine", "0").has_value());
  for (const char* p : {"2", "", "on"}) CHECK(reg.make("set_refine", p).error().code == chaos::Errc::invalid_argument);
}
