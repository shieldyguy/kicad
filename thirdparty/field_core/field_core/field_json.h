// field_json.h: JSON at the library's edges (the shapes are documented in field/SCENE.md).
#pragma once
#include <string>
#include "field.h"
#include "json.h"

namespace fp {
Scene scene_from_json(const js::Value &j);
js::Value plan_to_json(const Plan &p, const Scene &s);
js::Value prim_json(const Prim &q);
// scene text in, plan text out (what the CLI and the wasm entry use)
std::string plan_json_text(const std::string &scene_text, int indent = -1);
}  // namespace fp
