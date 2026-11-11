// field_json.h: JSON at the library's edges (the shapes are documented in field/SCENE.md).
#pragma once
#include <string>
#include "field.h"
#include "json.h"

namespace fp {
Scene scene_from_json(const js::Value &j);
// the inverse: scene_from_json(scene_to_json(s)) gives s back, every double to the bit when written with js::dump_exact
// (scene_json_text does): for saving the scene a plan was made from, and replaying it
js::Value scene_to_json(const Scene &s);
std::string scene_json_text(const Scene &s, int indent = -1);
js::Value plan_to_json(const Plan &p, const Scene &s);
js::Value prim_json(const Prim &q);
// scene text in, plan text out (what the CLI and the wasm entry use)
std::string plan_json_text(const std::string &scene_text, int indent = -1);
}  // namespace fp
