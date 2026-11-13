# The field planner core (Route Field), vendored unmodified from braid-field (see COMMIT and
# sync.sh).  A small C++17 library without dependencies: a Scene in, a Plan out.  Its own
# sin/cos/atan and no FP contraction keep its plans bit for bit equal to the core's own builds.

add_library( field_core STATIC
    field_core/band.cpp
    field_core/board.cpp
    field_core/chart.cpp
    field_core/field.cpp
    field_core/field_json.cpp
    field_core/grid.cpp
    field_core/power.cpp
    )

target_include_directories( field_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} )

target_compile_options( field_core PRIVATE
    $<$<OR:$<CXX_COMPILER_ID:Clang>,$<CXX_COMPILER_ID:AppleClang>,$<CXX_COMPILER_ID:GNU>>:
        -ffp-contract=off -fno-fast-math -Wno-unused-variable -Wno-unused-but-set-variable>
    $<$<CXX_COMPILER_ID:MSVC>:/fp:precise>
    )
