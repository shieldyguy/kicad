/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef __PNS_BRAID_BUNDLE_H
#define __PNS_BRAID_BUNDLE_H

#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include <geometry/seg.h>
#include <geometry/shape_line_chain.h>
#include <math/vector2d.h>

#include "pns_braid_plan.h"

namespace PNS {

/**
 * Geometry of a static two-layer braid (milestone 3): start pads, end pads and a spine
 * become, per net, a run of tracks and vias from its start pad to its end pad.
 *
 * Pure: nets are plain ints, nothing here touches a board, so it runs headless.  Obstacles
 * (milestone 4) come in through two optional callbacks in PARAMS; without them the board is
 * empty and the bundle is milestone 3's.
 *
 *   Lanes   are offsets from the spine by lane index times pitch, centred on the spine.  The
 *           spine's corners are rounded (segment-approximated arcs) so offset lanes never fold.
 *   Orders  the start lane order is the start pads' order across the first spine direction,
 *           the target order the end pads' order across the last one; BRAID_PLAN does the rest.
 *   Stages  one window per plan stage, one after another along the spine, on straight
 *           stretches only, between a runway at each end.  In a window the diving group drops
 *           to the back layer by a via at the window start, every net's lane moves from its
 *           lane before the stage to its lane after it (smoothstep, as the prototype's
 *           laneAt), and the group surfaces by a via at the window end.  The motion is held
 *           off the vias by a lead at both ends of the window, so every via sits where all
 *           lanes are still.
 *   Nudges  (milestone 5) the user may slide a stage along the spine: PARAMS::m_stageNudges
 *           asks for an offset from where the layout put the window by itself, and the window
 *           takes the legal spot nearest that, never passing its neighbours.
 *   Ends   a straight piece from each start pad to its lane at the bundle start, and from its
 *           lane at the bundle end to its end pad.  Real fanout is milestone 8.
 *
 *   Obstacles  the rounded spine is probed in cells along its arclength, on each layer, by
 *           lane-width segments along every lane and half lane (so a moving lane is covered
 *           too); blocked cells are bisected down to half a track width and become blocked
 *           spans.  Cell bounds sit at fixed steps along each straight's own line, so a
 *           stretch of spine that did not move probes exactly as before (the placer caches
 *           probe answers across rebuilds; the probes themselves are unchanged).  Probes in the runways know which net rides each lane and let that net's
 *           own copper through; in the body every copper counts.
 *   Push-off  a span blocked on both layers (a hole, a via, a through-hole pad) is passed
 *           sideways, wherever on the spine it lies: the stretch of spine around it is shifted
 *           to the side that needs the smaller shift (probed along the rounded spine, around
 *           its corners too), far enough that the whole shifted bundle is no longer blocked on
 *           both layers there.  A spine corner on that stretch moves out or in with it, by its
 *           miter.  A ramp leaves the spine before the stretch and one rejoins it after; they
 *           may cross a corner (the corner goes), start at a corner when they would end too
 *           close to it, steepen up to 60 degrees and shorten their lead near the spine's ends
 *           or a corner, and run straight to a moved corner when it is too close to their own
 *           bend.  The corner rounding above makes every bend, so every rule of a rounded spine
 *           holds.  A detour is tried only when it sharpens no corner, and kept only when the
 *           bundle built on it has fewer spans blocked on both layers and none on the detour.
 *           An obstacle that needs more than MAX_DEFLECT_WIDTHS bundle widths, or whose every
 *           detour is itself blocked, stays a problem.  The deflected spine is what everything
 *           below follows; the user's spine itself is not changed, though a moved corner is no
 *           longer on the deflected one.
 *   Underpasses  a span blocked on the front layer and open on the back one: every net dives
 *           before it and surfaces after it, at the nearest spots where every lane's via is
 *           clear, lane order unchanged.  Blocked on the back layer only: no stage there.
 *           Blocked on both, and no detour found: a problem, reported.
 *   Merging  a net's back-layer stretches (its stage, the underpasses) that nearly touch, with
 *           the back layer open between them, merge and save two vias; stages go right before
 *           an underpass when they can, so the diving group stays down through it.
 *
 * Nets sharing a layer never cross: the nets on the front layer through a stage keep their
 * relative order (BRAID_PLAN guarantees it), so do the nets of the diving group, and the lane
 * motion is a convex blend of two such orders.
 */
class BRAID_BUNDLE
{
public:
    struct PAD_END
    {
        VECTOR2I m_pos;
        int      m_net;
    };

    struct PARAMS
    {
        int m_trackWidth = 0;
        int m_clearance = 0;
        int m_viaDiameter = 0;
        int m_viaDrill = 0;
        int m_frontLayer = 0;   ///< The layer every net starts and ends on (PNS layer).
        int m_backLayer = 0;    ///< The layer the diving groups run on (PNS layer).

        /**
         * Would a track of the bundle's width along aSeg on aLayer collide with something?
         * aNet is the bundle net riding there, whose own copper is no obstacle to it, or -1
         * when every copper counts.  Optional.
         */
        std::function<bool( const SEG& aSeg, int aLayer, int aNet )> m_trackBlocked;

        /// Would a via of aNet (or -1, as above) at aPos collide with something?  Optional.
        std::function<bool( const VECTOR2I& aPos, int aNet )> m_viaBlocked;

        /**
         * Per stage, in stage order, how far along the spine (IU) the user asks its window to
         * move from where the layout puts it on its own (BaseWindows()).  Missing entries are
         * zero.  A request is a wish: the window lands on the legal spot nearest it (see
         * Windows()), and with no legal spot at all the nudges are dropped.
         */
        std::vector<double> m_stageNudges;

        /**
         * (milestone 5) Hand-made B.Cu groups, in bundle nets, for BRAID_PLAN.  Used when they
         * are valid for the start and target orders this spine gives, else the plan's own
         * automatic groups are (Plan()->UsesHandMadeGroups() says which).
         */
        std::optional<std::vector<std::vector<int>>> m_groups;
    };

    /// A stretch of the rounded spine, in arclength (IU).
    struct SPAN
    {
        double m_s0;
        double m_s1;
    };

    enum class PROBLEM_KIND
    {
        CORNER,         ///< A corner got less than the full radius.
        SQUEEZED,       ///< The stages did not fit around the obstacles and were squeezed.
        BLOCKED_BOTH,   ///< Copper on both layers across the bundle: it cannot pass there.
        NO_VIA_SPOT     ///< An underpass found no clear spot for its vias on one side.
    };

    struct PROBLEM
    {
        PROBLEM_KIND m_kind;
        double       m_s0;
        double       m_s1;
    };

    static const char* ProblemName( PROBLEM_KIND aKind );

    enum class PIECE_KIND
    {
        TRACK,
        VIA
    };

    struct PIECE
    {
        PIECE_KIND       m_kind = PIECE_KIND::TRACK;
        int              m_layer = 0;   ///< TRACK only.
        SHAPE_LINE_CHAIN m_line;        ///< TRACK only, straight segments.
        VECTOR2I         m_pos;         ///< VIA only.
    };

    /// One net from start pad to end pad: track, via, track, ... in order.
    struct RUN
    {
        int                m_net = -1;
        VECTOR2I           m_startPad;
        VECTOR2I           m_endPad;
        VECTOR2I           m_bodyStart;   ///< The net's lane at the bundle start.
        VECTOR2I           m_bodyEnd;     ///< The net's lane at the bundle end.
        std::vector<SPAN>  m_backSpans;   ///< Where the net runs on the back layer.
        std::vector<PIECE> m_pieces;
    };

    /// A detour around something blocked on both layers.
    struct DEFLECTION
    {
        VECTOR2I m_from;    ///< Where the detour leaves the spine it deflects.
        VECTOR2I m_to;      ///< Where it rejoins it.
        double   m_shift;   ///< Sideways, to the left of the spine's direction (IU).
    };

    /// A stage window along the rounded spine, in arclength (IU).
    struct WINDOW
    {
        int    m_stage;
        double m_s0;
        double m_s1;
    };

    /**
     * @param aStart start pads, one per net.
     * @param aEnd end pads, one per net, the same nets as aStart.
     * @param aSpine the spine polyline, start first.
     */
    BRAID_BUNDLE( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                  const std::vector<VECTOR2I>& aSpine, const PARAMS& aParams );
    ~BRAID_BUNDLE();

    /// False with no nets, start and end not the same distinct nets, or a spine with no length.
    bool IsValid() const { return m_valid; }

    /**
     * False when the geometry had to give way: a corner got less than the full radius (its
     * segments were too short), the stages did not fit on the open straight stretches between
     * the runways and were squeezed, or an obstacle could not be passed.  The runs are still
     * built, but spacing and clearance are not promised.  Problems() says where and why.
     */
    bool Fits() const { return m_fits; }

    const std::vector<PROBLEM>& Problems() const { return m_problems; }

    /// Spans where a lane-width track on aLayer (front or back) would hit an obstacle.
    const std::vector<SPAN>& Blocked( int aLayer ) const;

    /// Stretches where every net runs on the back layer, vias at both ends.
    const std::vector<SPAN>& Underpasses() const { return m_underpasses; }

    /// Obstacle callbacks made while building, for timing.
    int ProbeCount() const { return m_probes; }

    /// The topology the geometry follows; null when invalid.
    const BRAID_PLAN* Plan() const { return m_plan.get(); }

    /// One run per net, in start-lane order.
    const std::vector<RUN>& Runs() const { return m_runs; }

    const RUN* RunOf( int aNet ) const;

    int ViaCount() const;

    /// Distance between neighbouring lanes.
    int Pitch() const { return m_pitch; }

    /// The rounded spine, start first.
    const std::vector<VECTOR2I>& RoundedSpine() const { return m_roundedSpine; }

    /// The spine the lanes follow before rounding: the user's vertices plus the detours'.
    const std::vector<VECTOR2I>& DeflectedSpine() const { return m_deflectedSpine; }

    /// The detours taken around what is blocked on both layers, in the order they were found.
    const std::vector<DEFLECTION>& Deflections() const { return m_deflections; }

    /// Spans still blocked on both layers (BLOCKED_BOTH problems).
    int BlockedBothCount() const { return countProblems( PROBLEM_KIND::BLOCKED_BOTH ); }

    double Length() const { return m_length; }

    /// Straight stretch at each end of the spine where lanes hold still for the end pieces.
    double Runway() const { return m_runway; }

    /**
     * The stage windows, in stage order (Windows()[k].m_stage == k), after the nudges.  A
     * nudged window keeps every rule an un-nudged one keeps: on one straight, clear of what is
     * blocked on either layer, a gap clear of the underpasses and of its neighbours (it never
     * passes one: windows keep their stage order), its vias on clear spots, inside the body.
     * It lands on the legal spot nearest the one asked for, and stops at a neighbour's window.
     */
    const std::vector<WINDOW>& Windows() const { return m_windows; }

    /// The windows as laid out with no nudges: what PARAMS::m_stageNudges are counted from.
    const std::vector<WINDOW>& BaseWindows() const { return m_baseWindows; }

    /// How far stage aStage's window ended up from its base window (IU); 0 for no such stage.
    double StageNudge( int aStage ) const;

    /**
     * The arclength of the rounded spine's point nearest aP, and with aDistance, how far aP
     * is from it.  For handles: a cursor along the spine becomes a place on it.
     */
    double ArclengthAt( const VECTOR2I& aP, double* aDistance = nullptr ) const;

    /// Net aNet's lane from arclength aS0 to aS1, through the rounded spine's vertices between.
    SHAPE_LINE_CHAIN LaneLine( int aNet, double aS0, double aS1 ) const;

    /// Radius the spine's corners are rounded to.
    double CornerRadius() const { return m_radius; }

    /// The point at arclength aS, aOffset to the left of the rounded spine.
    VECTOR2I PointAt( double aS, double aOffset = 0.0 ) const;

    /// Net aNet's lane point at arclength aS: on its lane, moving lanes included.
    VECTOR2I LanePoint( int aNet, double aS ) const;

    /**
     * Where net aNet dives for its stage: the via at the start of its back-layer stretch that
     * holds its stage window (which may begin earlier, merged with an underpass), and that
     * stretch's start arclength.  False for a net that does not dive or an invalid bundle.
     */
    bool DiveAt( int aNet, VECTOR2I& aPos, double& aS ) const;

    /// Distance from the spine to the outermost lanes.
    double HalfWidth() const { return ( m_lanes - 1 ) / 2.0 * m_pitch; }

private:
    void   build( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                  const std::vector<VECTOR2I>& aSpine );
    void   roundSpine( const std::vector<VECTOR2D>& aSpine );
    void   pushOff( std::vector<VECTOR2D>& aSpine,
                    const std::function<void( const std::vector<VECTOR2D>& )>& aShape );
    bool   deflect( std::vector<VECTOR2D>& aSpine, const SPAN& aSpan, int aSpans, int& aTrials,
                    const std::function<void( const std::vector<VECTOR2D>& )>& aShape );
    bool   shiftBlockedBoth( double aS0, double aS1, double aShift );
    int    countProblems( PROBLEM_KIND aKind ) const;
    void   probeObstacles();
    bool   cellBlocked( double aA, double aB, int aLayer );
    void   findUnderpasses();
    void   layoutWindows();
    bool   placeWindows( const std::vector<double>& aMotion, bool aBeforeUnderpasses );
    bool   nudgeWindows();
    void   lineBounds( const VECTOR2D& aA, const VECTOR2D& aT, double aLength, double aCoarse,
                       std::vector<double>& aOut ) const;
    double windowFrom( int aStage, double aS0, double aLength ) const;
    bool   viaSpotOk( double aS, const std::vector<std::pair<double, int>>& aLanes ) const;
    void   buildRuns( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd );
    std::vector<SPAN> backSpansOf( int aNet ) const;
    bool   overlaps( const std::vector<SPAN>& aSpans, double aA, double aB ) const;
    void   addProblem( PROBLEM_KIND aKind, double aS0, double aS1 );

    double   laneAt( int aNet, double aS ) const;
    double   offsetOf( double aLane ) const;
    VECTOR2D pointAt( double aS, double aOffset ) const;
    VECTOR2D vertexAt( int aVertex, double aOffset ) const;

    PARAMS                      m_params;
    bool                        m_valid;
    bool                        m_fits;
    std::unique_ptr<BRAID_PLAN> m_plan;
    int                         m_lanes;
    int                         m_pitch;
    double                      m_radius;
    double                      m_length;
    double                      m_runway;
    double                      m_lead;
    double                      m_step;     ///< Finest obstacle resolution along the spine.
    mutable int                 m_probes;

    // The rounded spine: vertices, per segment unit tangent and left normal, cumulative
    // arclength at each vertex, and whether a segment belongs to a rounded corner.
    std::vector<VECTOR2D>       m_path;
    std::vector<VECTOR2D>       m_tangent;
    std::vector<VECTOR2D>       m_normal;
    std::vector<double>         m_cum;
    std::vector<bool>           m_onArc;
    std::vector<VECTOR2I>       m_roundedSpine;
    std::vector<VECTOR2I>       m_deflectedSpine;
    std::vector<DEFLECTION>     m_deflections;

    std::vector<std::pair<int, int>> m_corners;   ///< Path vertices of sharpened corners.
    std::vector<SPAN>           m_straights;      ///< Straight stretches of the rounded spine.

    std::vector<SPAN>           m_blockedFront;
    std::vector<SPAN>           m_blockedBack;
    std::vector<SPAN>           m_underpasses;
    std::vector<PROBLEM>        m_problems;

    std::vector<WINDOW>         m_windows;
    std::vector<WINDOW>         m_baseWindows;
    std::vector<RUN>            m_runs;
};

} // namespace PNS

#endif // __PNS_BRAID_BUNDLE_H
