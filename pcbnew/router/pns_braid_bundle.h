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

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <geometry/seg.h>
#include <geometry/shape_line_chain.h>
#include <math/box2.h>
#include <math/vector2d.h>

#include "pns_braid_arcs.h"
#include "pns_braid_fan_params.h"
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
 *   Spine   the user's vertices are control points.  The spine the lanes follow is the one
 *           nearest them whose curvature the bundle can take: every corner is rounded to the
 *           full radius (half width plus a pitch, so the innermost lane keeps a pitch of
 *           radius).  Where neighbouring corners have no room for that on the segment between
 *           them the spine cuts them: two turns the same way merge into one corner where the
 *           outer segments meet; an S-bend slides its two corners apart along the outer
 *           segments until the middle one is long enough; a corner next to an end slides along
 *           its far segment.  Only when none of that fits (a turn back on itself, a hairpin
 *           tighter than twice the radius, a sawtooth of tiny segments) is a vertex dropped,
 *           reported (CORNER) when the spine then passes more than half a width from it.  Where the rounded spine comes back within a bundle
 *           width of itself further along than half a turn, the loop between is cut straight
 *           across (CORNER too).  So lanes, offsets of a spine whose curvature and reach both
 *           hold a half width plus a pitch, never fold or cross: no spine the user can drag to
 *           gives copper through itself.  The ends stay where the user put them.
 *   Lanes   are offsets from that spine by lane index times pitch, centred on it.  The pitch is
 *           a function of arclength: the track pitch (width plus clearance) where no via is
 *           near, the via pitch (via diameter plus clearance) around every place vias stand (a
 *           stage window, an underpass's dive and surface rows), a via's reach either side of
 *           them (Spreads()).  Between, on a straight, the lanes spread and close again by a
 *           smoothstep long enough that no two neighbouring lanes come closer than the spacing
 *           (the stage motion's slope rule).  Where a spread would not land on a straight it
 *           stays spread further.  The spreads come from the windows and underpasses, which
 *           come from the probes, which follow the lanes: they are laid out again until they
 *           settle; a bundle that does not settle is built at the via pitch throughout
 *           (PARAMS::m_uniformPitch, PARAMS::m_uniformIfItFits).  The body's ends are tight,
 *           unless a fan leaves nets out there or has no room: then that end is spread, for
 *           the fan's hops and its 45 degree turns (PARAMS::m_spreadEndsForFans).  The track pitch is the width plus the lane gap
 *           (PARAMS::m_laneGap, the clearance by default).  Corners are rounded for the spread
 *           width wherever they are, a corner may hold a spread; detours are found for the
 *           tight width.
 *   Orders  the start lane order is the start pads' order across the first spine direction,
 *           the target order the end pads' order across the last one; BRAID_PLAN does the rest.
 *   Stages  one window per plan stage, one after another along the spine, on straight
 *           stretches only, between a runway at each end.  In a window the diving group drops
 *           to the back layer by a via at the window start, every net's lane moves from its
 *           lane before the stage to its lane after it (smoothstep, as the prototype's
 *           laneAt), and the group surfaces by a via at the window end.  The motion is held
 *           off the vias by a lead at both ends of the window, so every via sits where all
 *           lanes are still.  Windows that do not fit clear of the obstacles stand on the
 *           straights regardless (SQUEEZED, where they stand on something); when even the
 *           straights are too short the last one runs on past the spine's end until they fit
 *           (OVERRUN).  The motion is never steeper than the spacing allows.
 *   Nudges  (milestone 5) the user may slide a stage along the spine: PARAMS::m_stageNudges
 *           asks for an offset from where the layout put the window by itself, and the window
 *           takes the legal spot nearest that, never passing its neighbours.
 *   Fans   (milestone 8) the pieces between the pads and the lanes' ends, at both ends; see
 *           BRAID_FAN.  The body stops short of the pads: the spine is cut back at each end
 *           until the body keeps clear of that end's pads and, when the pads lie ahead of it,
 *           far enough for the fan (TrimStart(), TrimEnd()), past the spine's last bends if
 *           that is where the room is (the cut lands on a straight with the next corner's
 *           rounding whole, or on a vertex, within the fan's reach); where the spine is too
 *           short for that the fan is cramped (FAN_ROOM).  Each fan piece leaves its pad along
 *           the pad's long axis and sweeps into its lane's end on a curve, the lanes opening
 *           toward the pads as a delta (or, PARAMS::m_fan, turns 45 degrees once, the turns
 *           staggered), neighbouring pieces keeping the spacing; a piece that cannot be made clean
 *           on its layer tries another shape, then a hop to the other layer, then a walk around
 *           (PARAMS::m_fanWalk); failing all of those the net is left out (FanGaps()), its
 *           copper stopping at its lane's end.  A net of the last stage landing on a pad of the
 *           other layer stays down to it, saving a via, when that is clean.
 *
 *   Obstacles  the rounded spine is probed in cells along its arclength, on each layer, by
 *           lane-width segments along every lane and half lane (so a moving lane is covered
 *           too); blocked cells are bisected down to half a track width and become blocked
 *           spans.  Cell bounds sit at fixed steps along each straight's own line, so a
 *           stretch of spine that did not move probes exactly as before (the placer caches
 *           probe answers across rebuilds).  Probes in the runways know which net rides each
 *           lane and let that net's own copper through; in the body every copper counts.
 *   Detours  a stretch blocked on both layers (a hole, a via, a through-hole pad) is passed
 *           sideways, one obstacle at a time and locally: blocked stretches closer than
 *           JOIN_DETOUR_WIDTHS bundle widths are one obstacle; for it the smallest shift on
 *           each side that leaves the bundle's corridor open on a layer is found by probing
 *           only around it, the smaller taken (a tie goes left, the left of the spine's
 *           direction, unless PARAMS::m_detourHints asks for the other side within
 *           DETOUR_HYSTERESIS_WIDTHS widths), the control points around it are shifted with a
 *           ramp in and out, the spine refitted, and the detour kept when the bundle along it
 *           is not blocked on both layers anywhere between its ramps (probed there, nowhere
 *           else).  An obstacle too near an end of the body for a ramp back (or in) is passed
 *           by the body running shifted to that end, its fan starting from there.  Else the
 *           next shift, up to MAX_DEFLECT_WIDTHS widths; else the obstacle stays a problem
 *           (BLOCKED_BOTH).  Obstacles are taken from the spine's end back, so
 *           a detour leaves everything before it as it was.  What the bundle does at an
 *           obstacle therefore depends only on the obstacle and the spine within DetourReach()
 *           of it along the spine: no trial budget, nothing far away.
 *   Underpasses  a span blocked on the front layer and open on the back one: every net dives
 *           before it and surfaces after it, at the nearest spots where every lane's via is
 *           clear, lane order unchanged.  Blocked on the back layer only: no stage there.
 *           Blocked on both, and no detour found: a problem, reported.
 *   Merging  a net's back-layer stretches (its stage, the underpasses) that nearly touch, with
 *           the back layer open between them, merge and save two vias; stages go right before
 *           an underpass when they can, so the diving group stays down through it.
 *
 *   Peel-offs  (PARAMS::m_peel) a net whose end pad lies beside the spine leaves the bundle
 *           there (BRAID_EXITS on the spine as drawn decides who leaves by which edge; the plan's
 *           target puts them outermost, stages ordered by who leaves soonest).  The stage windows
 *           as laid out are handed to BRAID_PLAN::Schedule(); a net that would leave before its
 *           stage is done has the stages laid out again first fit, then is reported (LATE) and,
 *           when nets are still outside it there (INSIDE), left out at its exit, its copper
 *           stopping in its lane.  The remaining nets carry on in their lanes: the body narrows
 *           from the side the net left, its far edge straight, with no lane moving sideways
 *           (two lanes a tight pitch apart cannot both slope and keep their spacing; a centred
 *           re-centring would need the spine itself to bend).  The probes, underpasses and
 *           spreads follow the narrower body (laid out again until the exits stay put).  Each
 *           leaving net's peel is a fan of one net (BRAID_FAN) from its lane at its exit,
 *           leaving along the lane and turning out to its pad on a curve, checked against the
 *           board, the body, the fans and the peels before it, with the fans' fallbacks and a
 *           lead turned out of the bundle first when a hop's via needs room; failing all, it is
 *           left out at its exit (FanGaps(), m_peel).  An exit in an underpass leaves after it
 *           unless its pad is on the back layer.  With every net riding to the end nothing of
 *           the above runs: the bundle is the one of before.
 *
 *   Arcs   (BRAID_FAN_PARAMS::m_arcs, on by default) the copper is KiCad's arc tracks where it
 *           curves.  The rounded spine is lines and the corners' arcs, exactly; lanes offset
 *           from it are concentric arcs on its corners and lines on its straights; where lanes
 *           move (ramps, stage windows) they are biarcs within the chord error of their curves,
 *           joints shared by all the lanes moving together; fans, peels and walks are fitted to
 *           their chords the same way (no tighter than the fans bend, corners kept sharp, kept
 *           as chords where the fit would come nearer other copper than the chords did).  The
 *           bundle is still worked out on its chords (PIECE::m_chords); the placer probes them
 *           twice the chord error wider each side.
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

        /// (milestone 8) The pad's copper, as fans keep clear of it: a rectangle of this full
        /// size along the pad's own axes (a circle of m_size.x when m_round); zero, a point.
        VECTOR2I m_size = VECTOR2I( 0, 0 );
        double   m_orient = 0.0;     ///< Radians from the board's x axis to the pad's.
        bool     m_round = false;
        bool     m_onFront = true;   ///< On the bundle's front layer.
        bool     m_onBack = false;   ///< On its back (other) layer.

        /**
         * A pad on neither of the bundle's layers (an LGA on F.Cu under a bundle on inner
         * layers): a layer it is on that the bundle's vias reach, the fan's last track then
         * running there from a via beside the pad; -1 (the default) for none.
         */
        int      m_ownLayer = -1;
    };

    /**
     * (milestone 8) Copper of the bundle that a fan piece keeps clear of: a track segment of
     * net m_net on m_layer, or a via (m_layer -1, m_seg.A == m_seg.B).
     */
    struct COPPER
    {
        int m_net = -1;
        int m_layer = -1;
        SEG m_seg;

        /// Arcs: how far the body's arcs bow past this chord (trackCopper()): a fan keeps that
        /// much further from it (the fan walk keeps a margin of its own).
        int m_bow = 0;
    };

    struct PARAMS
    {
        int m_trackWidth = 0;
        int m_clearance = 0;

        /// (trial finding 5) A via's clearance to another bundle net's track or via, as the
        /// rules give it; 0 (the default) is m_clearance.  The via pitch keeps it.
        int m_viaClearance = 0;

        int m_viaDiameter = 0;
        int m_viaDrill = 0;

        /// The least gap between two holes (IU): the fans' vias keep it from each other as well
        /// as their copper's clearance.  0 (the default): the copper's clearance only.
        int m_holeClearance = 0;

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

        /**
         * Hysteresis for detours, kept by the caller (the placer passes the detours of the
         * bundle on show): an obstacle whose middle is within a bundle width of a hint's
         * m_at passes on the hint's side (m_side, +1 left of the spine's direction, -1 right)
         * unless the other side needs a shift smaller by more than DETOUR_HYSTERESIS_WIDTHS
         * bundle widths.  Without hints the result depends on nothing but the spine.
         */
        struct DETOUR_HINT
        {
            VECTOR2I m_at;
            int      m_side;
        };

        std::vector<DETOUR_HINT> m_detourHints;

        /**
         * (milestone 8) As m_trackBlocked and m_viaBlocked, for fan pieces: every copper but
         * aNet's own counts, the bundle's other pads included.  Optional; without them the fans
         * use m_trackBlocked and m_viaBlocked.  Fans always keep clear of the bundle's own pads
         * and pieces by geometry.
         */
        std::function<bool( const SEG& aSeg, int aLayer, int aNet )> m_fanTrackBlocked;
        std::function<bool( const VECTOR2I& aPos, int aNet )>        m_fanViaBlocked;

        /**
         * (milestone 8) Walk a fan piece around what is in its way: aPath, net aNet's piece on
         * aLayer from its lane's end to its pad, collides.  aOthers is the bundle's copper of
         * other nets near the fan.  Returns a path with the same ends, or an empty chain; the
         * fan checks what it gets as it checks its own pieces.  Optional.
         */
        std::function<SHAPE_LINE_CHAIN( const SHAPE_LINE_CHAIN& aPath, int aLayer, int aNet,
                                        const std::vector<COPPER>& aOthers )> m_fanWalk;

        /**
         * (milestone 8) The bundle built before this one, if any: a fan whose inputs (the lanes'
         * ends, the pads, the copper near them) are the same as that bundle's is taken from it,
         * not built again.  Only read while building.
         */
        const BRAID_BUNDLE* m_previous = nullptr;

        /**
         * One pitch along the whole bundle, the widest it needs (the via pitch once a via may
         * land anywhere): no spreads.  The bundle as it was before the pitch followed the vias;
         * also what a bundle falls back to when its spreads do not settle or it fits only so.
         */
        bool m_uniformPitch = false;

        /**
         * The copper gap between neighbouring lanes where no via is near: the track pitch is
         * the track width plus this.  Zero (the default) is the clearance; a gap below the
         * clearance is raised to it (LaneGapRaised() says so).  Lanes spread at vias to what the
         * vias need, never closer than this gap.
         */
        int m_laneGap = 0;

        /**
         * The steepest the outermost lane runs while the lanes spread or close (rise over run,
         * 1 is 45 degrees).  The spacing may ask for a gentler ramp than this; never steeper.
         */
        double m_rampSlope = 1.0;

        /**
         * The least radius the spine's corners are rounded to (IU).  The bundle's own radius
         * (half its width plus a pitch, the least that keeps the inner lane clear) when that is
         * larger: 0 (the default) is the bundle's own.
         */
        int m_minCornerRadius = 0;

        /**
         * How steeply nets cross lanes in a stage window, as a fraction of the steepest slope
         * the spacing allows (two lanes a pitch apart, both sloped, stay a track width plus the
         * clearance apart).  0.9 (the default, also the most) keeps a tenth to spare; less is a
         * longer crossing.
         */
        double m_crossingSlope = 0.9;

        /// A stage window's straight lead before and after its vias, beyond what keeps the
        /// crossing clear of them (IU): 0 (the default) adds nothing.
        int m_crossingLead = 0;

        /**
         * How much further than a via's clearance to a track (IU) the lanes hold the via
         * pitch before they close.  Negative (the default) is half a track width.
         */
        int m_spreadMargin = -1;

        /**
         * Also build the bundle at one pitch throughout when it does not fit with spreads, and
         * keep that when it fits.  Off by default: the switch changes the whole bundle (its
         * detours too), so what it does at an obstacle would no longer depend only on the spine
         * near it.  Spreads that do not settle always fall back to one pitch.
         */
        bool m_uniformIfItFits = false;

        /**
         * Pads nearer each other across the spine than this many track pitches are tied: their
         * order is not the spine's direction to decide.  Tied pads go in the order of their nets
         * at the other end (no crossing between them), else nearest the body first, front layer
         * first, then by net.  1 (the default) is one track pitch.
         */
        double m_tieAcross = 1.0;

        /**
         * (hero finding 9) Two pads tied across but one behind the other along the spine's end
         * and to one side of it (two pads of a row the spine ends beside): the nearer pad's net
         * takes the lane on the pads' side, whatever the other end's order, so that the fan to
         * the further pad does not pass over the nearer one.  Off by default (the other end's
         * order, no crossing); build() tries it when an end fan leaves a net out.
         */
        bool m_alongTies = false;

        /**
         * (trial finding 16) Build only as far as the problems, no runs or fans: what the one
         * pitch alternative is judged on.  Off by default; such a bundle is valid but has no
         * copper.
         */
        bool m_problemsOnly = false;

        /**
         * Lanes at the via pitch at the body's start ([0]) and end ([1]), the fans meeting them
         * spread.  A fan's hop to the other layer puts a via out of a lane's end, which needs a
         * via's room beside it.  Normally left to the bundle (m_spreadEndsForFans).
         */
        std::array<bool, 2> m_spreadEnds = { false, false };

        /**
         * When a fan leaves nets out, or an end is too close to its pads for a clean fan
         * (FAN_ROOM), with the ends at the track pitch: build again with the lanes spread at
         * those ends, and keep that when it does better.
         */
        bool m_spreadEndsForFans = true;

        /**
         * (trial 2, finding 3) The body cut back at the start ([0]) and end ([1]) for the fans'
         * room: a 45 degree fan's depth, the via fan's rows.  Off: only as far as keeps the body
         * clear of the pads.
         */
        std::array<bool, 2> m_fanRoom = { true, true };

        /**
         * When the room cut back for a fan leaves nets out at that end: build again without that
         * room and keep whichever leaves fewer ends out (the room must never leave the bundle
         * worse than without it).
         */
        bool m_fanRoomFallback = true;

        /// (milestone 8) The fans' shape: curved by default (BRAID_FAN_PARAMS).
        BRAID_FAN_PARAMS m_fan;

        /**
         * Differential pairs among the bundle's nets (P, N): each pair is planned as one unit
         * (BRAID_PLAN: it dives, surfaces and keeps its lanes together, never split across the
         * layers by a stage), and a fan hops both of a pair or neither when it can.  Empty by
         * default.
         */
        std::vector<std::pair<int, int>> m_pairs;

        /**
         * One layer change of the whole bundle (the user's, a handle along the spine): at this
         * arclength along the rounded spine (IU) every net vias to the back layer, its lanes
         * spread for the row of vias, and carries on there to its end pads, the end fan
         * arriving on the back layer.  Stages stand before it.  Unset (the default): none.
         */
        std::optional<double> m_layerChange;

        /// Peel-offs: nets leaving along the way (see PEEL_PARAMS).
        struct PEEL_PARAMS
        {
            /**
             * Nets may leave the bundle along the spine, each where it passes nearest its end
             * pad (BRAID_EXITS).  Off (the default), every net rides to the spine's end: the
             * bundle as it was before peel-offs.  On, with every end pad at the end, the same.
             */
            bool m_enabled = false;

            /// What the nets still in the bundle do where one leaves.
            enum class NARROWING
            {
                FAR_EDGE,   ///< Close ranks: carry on as they were (no gap opens: a net leaves
                            ///< from the edge); the body narrows on the side the net
                            ///< left from, its far edge straight (the default).  Probes,
                            ///< underpasses and the fans see the narrower body.
                FIXED       ///< The prototype's fixed lanes: as FAR_EDGE, but the body is still
                            ///< probed at its full width after nets leave.
            };

            NARROWING m_narrowing = NARROWING::FAR_EDGE;

            /// Same-side exits at least this far apart along the spine (IU); 0 (the default)
            /// is PEEL_PITCHES track pitches.
            int m_peelLength = 0;

            /// A net leaves at least this far from the body's start, and from its end (IU); 0
            /// (the default) is the body's runway, its straight stretch at each end, and at the
            /// end two peel lengths more: one to turn out, one clear of the end's fan.
            int m_endRoom = 0;

            /**
             * A pad the spine passes nearest within this of its end (IU) counts as at the end:
             * 0 (the default) is the end room (m_endRoom's) and two track pitches more, where a
             * net could not leave by a side before the end anyway.
             */
            int m_endZone = 0;

            /**
             * A pad at the end but off to its side: rides to the end (off, the default: the
             * end's fan takes pads beside and behind it too), or peels off just before the end
             * when it lies more to the side than m_aheadRatio times ahead (the prototype's way).
             */
            bool   m_peelNearEnd = false;
            double m_aheadRatio = 0.7;

            /**
             * The end pads a row alongside the spine's last stretch, to one side of it (a DIP
             * row the bundle runs along), at least m_rowPads of them within m_rowAngle degrees
             * of it: they drop off one by one by the side, as peel-offs (m_peelNearEnd for
             * that bundle), not into an end fan.  Off, as before.
             */
            bool   m_rowAlongside = true;
            int    m_rowPads = 3;
            double m_rowAngle = 30.0;

            /**
             * A peel with no clean way from its lane tries again from a lead out of the bundle:
             * a turn outward of each of these angles (degrees) on a radius of this many least
             * fan radii, so that a hop's via stands clear of the lanes beside it.
             */
            std::vector<double> m_leadAngles = { 30.0, 60.0, 90.0 };
            double              m_leadRadii = 2.0;

            /// The user's nudges of exits along the spine, by bundle net (BRAID_EXITS::NET::m_peel).
            std::map<int, double> m_nudges;

            /// Nets the user sent to the end: they ride the whole way whatever their pad.
            std::set<int> m_toEnd;

            /// Times the stages are laid out again (first fit, the earliest they go) when a
            /// net leaves before its stage is done (LATE) or the last stage runs to the end.
            int m_retries = 1;

            /// Rounds of stages, exits and probes until the exits stay put, at most.
            int m_rounds = 3;
        };

        PEEL_PARAMS m_peel;
    };

    /// A stretch of the rounded spine, in arclength (IU).
    struct SPAN
    {
        double m_s0;
        double m_s1;
    };

    enum class PROBLEM_KIND
    {
        CORNER,         ///< A turn too tight for the bundle: the spine was cut there.
        SQUEEZED,       ///< The stages did not fit around the obstacles: they stand on it.
        BLOCKED_BOTH,   ///< Copper on both layers across the bundle: it cannot pass there.
        NO_VIA_SPOT,    ///< An underpass found no clear spot for its vias on one side.
        OVERRUN,        ///< The stages need more spine than there is: the body runs on
                        ///< straight past the spine's end (and may not be committed).
        FAN_ROOM,       ///< (milestone 8) The spine ends too close to the pads for a clean
                        ///< fan, and is too short to be cut back far enough.
        UNSETTLED       ///< (trial finding 7) The lanes did not spread to a via's pitch here
                        ///< (the spreads did not settle), and one pitch throughout did worse.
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
        /// TRACK only: the copper.  Straight segments, or with BRAID_FAN_PARAMS::m_arcs arcs and
        /// lines once the bundle is built (its chords while it is being built).
        SHAPE_LINE_CHAIN m_line;

        /// TRACK only, with BRAID_FAN_PARAMS::m_arcs: the chords m_line stands for, what the
        /// bundle was worked out on.  Empty without arcs.
        SHAPE_LINE_CHAIN m_chords;
        VECTOR2I         m_pos;         ///< VIA only.
        bool             m_fan = false; ///< (milestone 8) Part of a fan, not of the body.
    };

    /// How a fan piece reached its pad.
    enum class FAN_HOW
    {
        NONE,       ///< It did not: the net is left out at that end.
        STRAIGHT,   ///< By the construction: the curve (the delta's or its own), or (staircase)
                    ///< out of the pad, one 45 degree turn, into the lane.
        SHAPED,     ///< Another shape on the layer it arrives on.
        HOP,        ///< Through a via and a run on the other layer.
        DOWN,       ///< On the other layer the whole way, the net staying down to its pad.
        WALKED      ///< Walked around what was in its way (PARAMS::m_fanWalk).
    };

    /**
     * One net from start pad to end pad, in order: a track, then a via and a track on the other
     * layer, and so on.  Fan pieces (m_fan) come first and last; a fan track and the body's track
     * on the same layer follow each other where they meet.
     */
    struct RUN
    {
        int                m_net = -1;
        VECTOR2I           m_startPad;
        VECTOR2I           m_endPad;
        VECTOR2I           m_bodyStart;   ///< The net's lane at the bundle start.
        VECTOR2I           m_bodyEnd;     ///< The net's lane at the bundle end, or at its exit.
        double             m_bodyEndS = 0.0;   ///< Where its body ends: the length, or its exit.
        bool               m_bodyEndsDown = false;   ///< Its body ends on the back layer.
        std::vector<SPAN>  m_backSpans;   ///< Where the net runs on the back layer.
        std::vector<PIECE> m_pieces;
        FAN_HOW            m_startFan = FAN_HOW::NONE;   ///< How the start fan reached the pad.
        FAN_HOW            m_endFan = FAN_HOW::NONE;
    };

    /// (milestone 8) A net whose fan at one end could not be made clean: it is left out there.
    struct FAN_GAP
    {
        int      m_net;
        bool     m_atEnd;   ///< False at the start pads.
        VECTOR2I m_lane;    ///< Where the net's copper stops: its lane's end.
        VECTOR2I m_pad;
        bool     m_peel = false;   ///< At the net's exit along the way, not at the spine's end.
    };

    /**
     * A net leaving the bundle along the way (peel-offs): its peel from its lane at m_s to its
     * pad.  END nets have none.
     */
    struct EXIT
    {
        int                m_net = -1;
        BRAID_EXITS::SIDE  m_side = BRAID_EXITS::SIDE::END;   ///< LEFT is lane 0's edge.
        double             m_s = 0.0;       ///< Where it leaves, along the rounded spine.
        double             m_pref = 0.0;    ///< Where it would like to leave.
        int                m_rank = 0;      ///< Among its side's exits, 0 leaves first.
        VECTOR2I           m_lane;          ///< Its lane there: where the peel starts.
        VECTOR2I           m_pad;
        int                m_layer = 0;     ///< The layer it leaves on.
        bool               m_drawn = true;  ///< False: left out at its exit for a problem
                                            ///< (INSIDE, LATE); its copper stops at m_lane.
        FAN_HOW            m_how = FAN_HOW::NONE;   ///< How the peel reached its pad.
    };

    /// A detour around something blocked on both layers.
    struct DEFLECTION
    {
        VECTOR2I m_from;    ///< Where the detour leaves the spine it deflects.
        VECTOR2I m_to;      ///< Where it rejoins it.
        double   m_shift;   ///< Sideways, to the left of the spine's direction (IU).
        VECTOR2I m_at;      ///< The middle of the obstacle's stretch on the spine before it.
    };

    /// A stage window along the rounded spine, in arclength (IU).
    struct WINDOW
    {
        int    m_stage;
        double m_s0;
        double m_s1;
    };

    /**
     * Where the lanes stand at the via pitch, in arclength: flat from m_s0 to m_s1, spreading
     * from m_in and closing until m_out (each on one straight).  An infinite m_s0 (m_s1) runs
     * the spread from the bundle's start (to its end).
     */
    struct SPREAD
    {
        double m_in;
        double m_s0;
        double m_s1;
        double m_out;
    };

    /**
     * @param aStart start pads, one per net.
     * @param aEnd end pads, one per net, the same nets as aStart.
     * @param aSpine the spine polyline, start first.
     */
    BRAID_BUNDLE( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                  const std::vector<VECTOR2I>& aSpine, const PARAMS& aParams );
    ~BRAID_BUNDLE();

    BRAID_BUNDLE& operator=( BRAID_BUNDLE&& aOther );

    /// False with no nets, start and end not the same distinct nets, or a spine with no length.
    bool IsValid() const { return m_valid; }

    /**
     * False when the geometry had to give way: a turn too tight for the bundle was cut, the
     * stages did not fit on the open straight stretches (they stand on what is blocked, or the
     * body runs on past the spine's end), or an obstacle could not be passed.  The runs are
     * still built, lanes never closer than the spacing; clearance to the board is not promised
     * where a problem is.  Problems() says where and why.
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

    /// Distance between neighbouring lanes where they are spread for vias: the widest pitch.
    int Pitch() const { return m_pitch; }

    /// Distance between neighbouring lanes where no via is near (Pitch() when uniform).
    int TightPitch() const { return m_tight; }

    /// Distance between neighbouring lanes at arclength aS.
    double PitchAt( double aS ) const { return pitchAt( aS ); }

    /// Distance from the spine to the outermost lanes at arclength aS.
    double HalfWidthAt( double aS ) const { return ( m_lanes - 1 ) / 2.0 * pitchAt( aS ); }

    /// The bundle's width at arclength aS: the outermost lanes' distance plus a pitch.
    double WidthAt( double aS ) const { return 2.0 * HalfWidthAt( aS ) + pitchAt( aS ); }

    /// The bundle's width where no via is near.
    double TightWidth() const { return ( m_lanes - 1 ) * (double) m_tight + m_tight; }

    /// Where the lanes are spread to the via pitch, in arclength order.
    const std::vector<SPREAD>& Spreads() const { return m_spreads; }

    /// The lanes spread at the body's start (aEnd 0) or end (1) for the fans' hops there.
    bool EndSpread( int aEnd ) const { return m_params.m_spreadEnds[aEnd & 1]; }

    /// Built at one pitch throughout: asked for (PARAMS::m_uniformPitch), or fallen back to.
    bool UniformPitch() const { return m_uniform; }

    /// (trial finding 7) One pitch throughout, fallen back to: the spreads did not settle and
    /// that had fewer problems.  Unsettled spreads kept instead are UNSETTLED problems.
    bool UniformFallback() const { return m_uniform && !m_params.m_uniformPitch; }

    /// How long a spread takes to open or close along a straight (IU).
    double RampLength() const { return m_ramp; }

    /// The crossing slope the stage windows were laid out at (PARAMS::m_crossingSlope, or
    /// steeper when the spine had no room for the crossings as gentle as asked).
    double CrossingSlopeUsed() const { return m_crossingUsed; }

    /// Were the crossings made steeper than asked, for want of spine?
    bool CrossingSteepened() const { return m_crossingUsed > m_params.m_crossingSlope + 1e-9; }

    /// The copper gap between neighbouring lanes where no via is near.
    int LaneGap() const { return m_laneGap; }

    /// PARAMS::m_laneGap asked for less than the clearance: the clearance is used instead.
    bool LaneGapRaised() const { return m_laneGapRaised; }

    /// The rounded spine, start first.
    const std::vector<VECTOR2I>& RoundedSpine() const { return m_roundedSpine; }

    /**
     * The spine the lanes follow before rounding: the user's vertices as fitted to the
     * bundle's curvature (cut corners merged, slid or dropped), plus the detours'.
     */
    const std::vector<VECTOR2I>& DeflectedSpine() const { return m_deflectedSpine; }

    /// The widest bundle width: the outermost lanes' distance plus a pitch, spread for vias.
    double Width() const { return 2.0 * HalfWidth() + m_pitch; }

    /**
     * How far along the spine from an obstacle's blocked stretch its detour may reach: the
     * longest ramp at the largest shift, its lead and corners, and the joining distance.
     * Nothing further away changes how the bundle passes the obstacle.  Detours are found for
     * the bundle where no via is near (TightWidth()); a spread over one later is probed as built.
     */
    double DetourReach() const;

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

    /// (hero finding 1) What stopped a stage nudge short of the spot asked for.
    enum class NUDGE_STOP
    {
        NONE,         ///< It landed where asked (within a step).
        BODY_START,   ///< The spot is before the room the stages keep from the body's start.
        BODY_END,     ///< ... past the room they keep from its end.
        NEIGHBOUR,    ///< A neighbouring stage is there, or the stages after it need the room.
        CORNER,       ///< The spine bends there: a stage stands on one straight.
        BLOCKED,      ///< Copper there, on one layer or the other, across the lanes.
        UNDERPASS,    ///< An underpass and its vias are there.
        SPREAD,       ///< The lanes' spread for its vias has no straight to open or close on.
        VIA_SPOT,     ///< Its vias have no clear spot there.
        NO_ROOM       ///< No legal spot for every stage at once: the nudges were dropped.
    };

    static const char* NudgeStopWords( NUDGE_STOP aStop );

    /// Per stage nudged (PARAMS::m_stageNudges not zero): asked, got, and what stopped it.
    struct NUDGE_NOTE
    {
        int        m_stage = 0;
        double     m_asked = 0.0;   ///< IU, from the base window.
        double     m_got = 0.0;     ///< IU, from the base window.
        NUDGE_STOP m_stop = NUDGE_STOP::NONE;
        double     m_at = 0.0;      ///< Where the spot asked for begins, along the spine.
        bool       m_squeezed = false;   ///< It stands on what is blocked (SQUEEZED).
    };

    const std::vector<NUDGE_NOTE>& NudgeNotes() const { return m_nudgeNotes; }

    /**
     * The arclength of the rounded spine's point nearest aP, and with aDistance, how far aP
     * is from it.  For handles: a cursor along the spine becomes a place on it.
     */
    double ArclengthAt( const VECTOR2I& aP, double* aDistance = nullptr ) const;

    /// Net aNet's lane from arclength aS0 to aS1, through the rounded spine's vertices between.
    SHAPE_LINE_CHAIN LaneLine( int aNet, double aS0, double aS1 ) const;

    /// Radius the spine's corners are rounded to.
    double CornerRadius() const { return m_radius; }

    /// (hero finding 8) Each corner kept as an arc (BRAID_FAN_PARAMS::m_arcs): its radius and
    /// turn (radians), in order.  A gentle bend's radius may be larger than CornerRadius().
    std::vector<std::pair<double, double>> CornerArcs() const
    {
        std::vector<std::pair<double, double>> out;

        for( const PATH::ARC& arc : m_sp.m_arcs )
            out.emplace_back( arc.m_radius, std::abs( arc.m_sweep ) );

        return out;
    }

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

    /// Distance from the spine to the outermost lanes where they are spread: the widest.
    double HalfWidth() const { return ( m_lanes - 1 ) / 2.0 * m_pitch; }

    /// (milestone 8) Nets left out at an end: no clean fan piece reached the pad.
    const std::vector<FAN_GAP>& FanGaps() const { return m_fanGaps; }

    /// Peel-offs: some net leaves along the way (PARAMS::m_peel on, a pad beside the spine).
    bool PeelsOff() const { return m_peelOn; }

    /// The nets leaving along the way, by where they leave (then side, then rank).
    const std::vector<EXIT>& Exits() const { return m_exits; }

    /// A net's exit, or null for a net riding to the end.
    const EXIT* ExitOf( int aNet ) const;

    /**
     * What the exits cannot have (BRAID_PLAN::Problems(), arclengths along the rounded spine):
     * INSIDE, LATE, CROWDED, PAST_END.  A net INSIDE or LATE is left out at its exit.
     */
    const std::vector<BRAID_EXITS::PROBLEM>& ExitProblems() const { return m_exitProblems; }

    /// Same-side exits at least this far apart (IU).
    double PeelLength() const { return m_peelLength; }

    /**
     * The lanes still in the bundle at arclength aS, as their offsets from the spine: the
     * outermost two (aLo the lane-0 side).  The whole width with no net gone.
     */
    void LaneOffsets( double aS, double& aLo, double& aHi ) const;

    /// Where the stage layout was asked to go first fit, for a net leaving before its stage
    /// was done (PARAMS::m_peel.m_retries).
    bool StagesRetried() const { return m_stagesFirstFit; }

    /// How far the spine was cut back at its start and at its end for the fans (IU).
    double TrimStart() const { return m_trim[0]; }
    double TrimEnd() const { return m_trim[1]; }

    /// Fan pieces at both ends that went through the other layer (HOP).
    int FanHops() const;

    /// Fan pieces at both ends walked around something (WALKED).
    int FanWalks() const;

    /// Vias of the fans at both ends (the via fans' and the hops'), peels not counted.
    int ViaFanVias() const;

    /**
     * Facing rows (BRAID_FAN_PARAMS::m_facingRows): no body, each net one curve from its start
     * pad to its end pad.
     */
    bool Direct() const { return m_direct; }

    /// (trial 2, finding 4) Why facing rows did not go pad to pad, when the body left nets out.
    enum class DIRECT_REFUSAL
    {
        NONE,        ///< Not tried: every net connects through the body, or no rows.
        STAGES,      ///< The rows' orders cross: m_count stages.
        PEELS,       ///< Nets leave along the way.
        NOT_FACING,  ///< m_net's pads do not face each other (m_angle degrees off).
        OFF_FRONT,   ///< m_net's pads are not both on the front layer.
        UNPAIRED,    ///< Not every net has one pad in each row.
        ORDER,       ///< The rows are not in the same order across.
        TOO_CLOSE,   ///< The rows are closer than a track's room.
        BLOCKED,     ///< m_net's curve is blocked: by other copper at m_seg on m_layer (m_other)
                     ///< or, m_other false, by the pads or its neighbour's curve.
        NO_BETTER    ///< m_count nets pad to pad, no more than the body connects (a tie
                     ///< goes pad to pad when the body uses vias).
    };

    struct DIRECT_WHY
    {
        DIRECT_REFUSAL m_kind = DIRECT_REFUSAL::NONE;
        int            m_net = -1;
        int            m_count = 0;
        int            m_blocked = 0;   ///< BLOCKED: how many nets' curves are.
        double         m_angle = 0.0;
        SEG            m_seg;
        int            m_layer = -1;
        bool           m_other = false;
    };

    const DIRECT_WHY& DirectWhy() const { return m_directWhy; }

    /// Where the bundle changes layer as a whole (PARAMS::m_layerChange, clamped to the body),
    /// or unset.
    std::optional<double> LayerChange() const
    {
        if( !LayerChanged() )
            return std::nullopt;

        return m_underpasses.back().m_s0;
    }

    bool LayerChanged() const
    {
        return m_params.m_layerChange && !m_underpasses.empty()
               && m_underpasses.back().m_s1 >= m_length - 1.0;
    }

    /// The most rows of the via fans at the two ends (BRAID_FAN::PlanVias()); 0 for none.
    int ViaFanRows() const { return std::max( m_viaFanRows[0], m_viaFanRows[1] ); }

    /// Vias saved by nets staying on the other layer down to their end pad (DOWN).
    int ViasSaved() const;

    /// Which ends' fans (0 start, 1 end) were taken from PARAMS::m_previous, not built.
    bool FanReused( int aEnd ) const { return m_fanReused[aEnd & 1]; }

    /// Board probes the fans made (part of ProbeCount()).
    int FanProbeCount() const { return m_fanProbes; }

    /**
     * For timing (the tests): while on, every bundle built adds its wall time per phase (the
     * probes, the settle rounds, the second build for spread ends, the fans, ...) to a table.
     * Off by default, and then nothing is timed.
     */
    static void        SetProfiling( bool aOn );
    static void        ResetProfile();
    static std::string ProfileText();

private:
    /**
     * A polyline with per segment tangents, normals and arclengths: the rounded spine.  With
     * arcs (BRAID_FAN_PARAMS::m_arcs) its corners are also kept as the arcs they are chords of,
     * and a point on one (PointAt()) is on the arc, offsets on the concentric arc: the chords
     * are the arclength's measure and the probes' cells, the arcs where the copper runs.
     */
    struct PATH
    {
        /// A corner kept as its arc: from arclength m_s0 to m_s1, spine point m_from (relative
        /// to m_centre) turning m_sweep (signed, positive left) on m_radius.
        struct ARC
        {
            double   m_s0;
            double   m_s1;
            VECTOR2D m_centre;
            VECTOR2D m_from;
            double   m_radius;
            double   m_sweep;
        };

        std::vector<VECTOR2D> m_pts;
        std::vector<VECTOR2D> m_tangent;
        std::vector<VECTOR2D> m_normal;
        std::vector<double>   m_cum;
        std::vector<bool>     m_onArc;
        std::vector<ARC>      m_arcs;    ///< In arclength order; empty without arcs.

        /// (hero finding 4) The ramps' measure of length (rampU()) at arclengths m_us (the
        /// vertices): arclength on the straights, less on the corners.  Empty: the arclength.
        std::vector<double>   m_us;
        std::vector<double>   m_ucum;

        /// The corner arc aS lies on (its ends included), or null.
        const ARC* ArcAt( double aS ) const;

        double   Length() const { return m_cum.empty() ? 0.0 : m_cum.back(); }
        VECTOR2D PointAt( double aS, double aOffset ) const;
        VECTOR2D VertexAt( int aVertex, double aOffset ) const;
        double   ArclengthAt( const VECTOR2D& aP, double* aDistance = nullptr ) const;
    };

    void   build( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                  const std::vector<VECTOR2I>& aSpine );
    void   buildAt( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                    const std::vector<VECTOR2I>& aSpine );

    /// Facing rows: the runs replaced by one curve each, pad to pad, when that connects more.
    void   facingRows( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd );
    void   setPitch( int aPitch );
    bool   settle( const std::vector<VECTOR2D>& aSpine, const std::vector<VECTOR2D>& aCuts,
                   const std::vector<VECTOR2D>& aLoops );
    std::vector<SPAN>   viaFlats() const;
    std::vector<SPREAD> spreadsFor( std::vector<SPAN> aFlats ) const;
    double rampEndRoom() const;
    double rampBefore( double aS ) const;
    double rampAfter( double aS ) const;

    /**
     * (hero finding 4) A ramp's measure of length along the spine at arclength aS: on a
     * straight the arclength, on a corner of radius R the arclength times 1 - H / R (H the
     * bundle's half width spread), so a ramp over a corner keeps every lane, the inside one
     * too, no steeper along its own length than on a straight (spacing kept by construction).
     * Ramps cross corners only with arcs (BRAID_FAN_PARAMS::m_arcs), else they stay on one
     * straight as before.
     */
    double rampU( double aS ) const;

    /// The arclength where rampU() is aU.
    double rampS( double aU ) const;

    /// Where a ramp ending at aS starts (aS itself when not finite), and where one starting
    /// at aS ends.
    double rampIn( double aS ) const;
    double rampOut( double aS ) const;

    /// Is arclength aS on a corner of the rounded spine?
    bool   onArcAt( double aS ) const;

    /// (hero finding 4) Corners left as chords: no ramp crosses them.
    std::vector<SPAN> m_rampBarriers;
    std::vector<double> rampSamples() const;
    bool   inRamp( double aS ) const;
    double windowsBegin() const;
    double windowsEnd() const;
    void   roundPath( const std::vector<VECTOR2D>& aSpine, PATH& aPath,
                      std::vector<std::pair<int, int>>* aSharpened ) const;
    void   geometry( const std::vector<VECTOR2D>& aSpine );
    void   cutLoops( std::vector<VECTOR2D>& aSpine, std::vector<VECTOR2D>& aCuts,
                     std::vector<VECTOR2D>& aLoops ) const;
    bool   detourAll( std::vector<VECTOR2D>& aSpine );
    /// aCombined: a second try, the obstacle widened over what the first try's best detour
    /// ran into (no further tries).
    bool   deflect( std::vector<VECTOR2D>& aSpine, const SPAN& aSpan, double& aLo,
                    bool aCombined = false );
    bool   blockedBoth( const PATH& aPath, double aS0, double aS1, double aShift );

    /**
     * (hero finding 3) How much of aPath from aS0 to aS1 the bundle (every lane and half lane,
     * every copper) finds blocked on the front layer: what an underpass would have to pass.
     * aSpans, when given, gets the blocked cells.
     */
    double frontBlocked( const PATH& aPath, double aS0, double aS1,
                         std::vector<SPAN>* aSpans = nullptr, double aShift = 0.0 );
    void   flagCuts( const std::vector<VECTOR2D>& aCuts, const std::vector<VECTOR2D>& aLoops );
    int    countProblems( PROBLEM_KIND aKind ) const;
    void   spreadUnsettled( const std::vector<VECTOR2D>& aSpine, const std::vector<VECTOR2D>& aCuts,
                            const std::vector<VECTOR2D>& aLoops );
    void   probeObstacles();
    bool   cellBlocked( double aA, double aB, int aLayer );
    void   findUnderpasses();
    void   layoutWindows();
    bool   placeWindows( const std::vector<double>& aMotion, bool aBeforeUnderpasses );
    /// aLoose: the windows stand on what is blocked already (SQUEEZED): a stage with no clear
    /// spot near the one asked for takes the nearest spot on a straight regardless.
    bool   nudgeWindows( bool aLoose = false );
    void   lineBounds( const VECTOR2D& aA, const VECTOR2D& aT, double aLength, double aCoarse,
                       std::vector<double>& aOut ) const;

    /// The first legal window start at or after aS0; aWhy, when given, says what made it later.
    /// aLength is in the ramps' measure (rampU()): a window may stand on corners as well as
    /// straights, a corner counting for as much of it as its inside lane keeps.
    double windowFrom( int aStage, double aS0, double aLength,
                       NUDGE_STOP* aWhy = nullptr ) const;

    /// Where a window of aLength (rampU()'s measure) starting at aS0 ends.
    double windowEnd( double aS0, double aLength ) const;

    /// A window's length in rampU()'s measure.
    double windowLength( double aS0, double aS1 ) const { return rampU( aS1 ) - rampU( aS0 ); }

    /// The stage windows' motion for a crossing slope aSlope (a share of what the spacing
    /// allows), per stage.
    std::vector<double> windowMotion( double aSlope ) const;
    bool   viaSpotOk( double aS, const std::vector<std::pair<double, int>>& aLanes ) const;
    void   buildRuns( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                      const std::set<int>& aStayDown );

    // Arcs (BRAID_FAN_PARAMS::m_arcs)
    /// Where lanes move sideways: the ramps and the stage windows' motion, in order.
    std::vector<SPAN> motionSpans() const;

    /// Net aNet's lane from aS0 to aS1 as arcs and lines: concentric arcs on the spine's
    /// corners, lines on its straights, biarcs where it moves (joints at aNodes there).
    SHAPE_LINE_CHAIN laneArcs( int aNet, double aS0, double aS1,
                               const std::vector<SPAN>& aMotion,
                               const std::vector<double>& aNodes ) const;

    /**
     * The track piece aPiece of aRun as copper for its fans and peels to keep clear of: its
     * chords cut to aRegion, each with how far a body piece's arcs (its aBody'th track piece)
     * bow past it (second; 0 without arcs).
     */
    std::vector<std::pair<SEG, int>> trackCopper( const RUN& aRun, const PIECE& aPiece,
                                                  size_t aBody, const BOX2I& aRegion ) const;

    /**
     * Every track piece's copper as arcs and lines, its chords kept (PIECE::m_chords): the
     * body's from laneArcs(), the rest (fans, peels, walks) fitted to their chords; such a
     * piece whose arcs come nearer another net's copper or a pad than the spacing (and than its
     * chords did) is fitted closer, then left as its chords.
     */
    void   arcify( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd );
    std::set<int> stayDownNets( const std::vector<PAD_END>& aEnd ) const;
    std::set<int> buildFans( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                             const std::set<int>& aStayDown );
    double fanReach() const;
    /// aShift: the lanes' middle off the spine, to its left (peel-offs: the narrowed body).
    /// aRoom false: only as far as keeps the body clear of the pads; aClear, when given, says
    /// how far that is (-1: never clear).
    double trimFor( const std::vector<VECTOR2D>& aSpine, const std::vector<PAD_END>& aPads,
                    const std::vector<int>& aOrder, int aPitch, double aRadius,
                    bool& aCramped, double aShift = 0.0, bool aRoom = true,
                    double* aClear = nullptr ) const;
    std::vector<SPAN> backSpansOf( int aNet ) const;
    bool   overlaps( const std::vector<SPAN>& aSpans, double aA, double aB ) const;

    // Peel-offs
    /**
     * The exits along the polyline aPts (IU, start first) for the end pads aEnd, the nets in
     * aStart lane order; aSides fixes each net's side when given.  BRAID_EXITS works with lane
     * 0 on its left; the bundle's lane 0 is on the right of the spine, so it is handed the
     * mirror image (x negated), the same arclengths.
     */
    /// The end pads of the nets aStart a row alongside the end of aPts, to one side of it
    /// (PEEL_PARAMS::m_rowAlongside)?
    bool parallelRow( const std::vector<VECTOR2D>& aPts, const std::vector<PAD_END>& aEnd,
                      const std::vector<int>& aStart ) const;

    std::unique_ptr<BRAID_EXITS> exitsAlong( const std::vector<VECTOR2D>& aPts,
                                             const std::vector<PAD_END>& aEnd,
                                             const std::vector<int>& aStart,
                                             const std::map<int, BRAID_EXITS::SIDE>* aSides ) const;

    /// The exits on the body as built: scheduled with its stage windows, the stages laid out
    /// again (and the probes taken again) until they agree.
    void   schedulePeels( const std::vector<PAD_END>& aEnd, const std::vector<VECTOR2D>& aSpine,
                          const std::vector<VECTOR2D>& aCuts, const std::vector<VECTOR2D>& aLoops );

    /// Fill m_exits and m_exitProblems from the plan's schedule; true when an exit moved.
    bool   takeExits( const std::vector<PAD_END>& aEnd );

    /// Where net aNet's body ends: its exit, else the spine's length.
    double bodyEndOf( int aNet ) const;

    /// Would a lane-width track along aSeg on aLayer come too near a pad of a net leaving along
    /// the way (but aNet's own)?  The probes do not see them: they are the bundle's own pads.
    bool   sidePadBlocked( const SEG& aSeg, int aLayer, int aNet ) const;

    /// Is net aNet still in the bundle at aS (for the probes: per m_probeGone)?
    bool   presentAt( int aNet, double aS ) const;

    /// The lowest and highest lane (fractional, moving lanes too) of the nets present over
    /// [ aA, aB ] as the probes see them; false when none is.
    bool   probeLanes( double aA, double aB, double& aLo, double& aHi ) const;

    /// Each leaving net's peel from its exit to its pad, after the fans (BRAID_FAN, one net).
    void   buildPeels( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd );
    void   addProblem( PROBLEM_KIND aKind, double aS0, double aS1 );

    double   laneAt( int aNet, double aS ) const;
    double   pitchAt( double aS ) const;

    /// Lane aLane's offset from the spine at arclength aS, at the pitch there.
    double   offsetOf( double aLane, double aS ) const;

    /// Lane aLane's offset where the lanes are spread: where vias stand.
    double   spreadOffsetOf( double aLane ) const;
    VECTOR2D pointAt( double aS, double aOffset ) const { return m_sp.PointAt( aS, aOffset ); }

    PARAMS                      m_params;
    bool                        m_valid;
    bool                        m_fits;
    bool                        m_alongPairs = false;   ///< (hero finding 9) PARAMS::m_alongTies
                                                        ///< would change an end's order.
    std::unique_ptr<BRAID_PLAN> m_plan;
    int                         m_lanes;
    int                         m_pitch;    ///< Spread (widest) pitch; the corners' too.
    int                         m_tight;    ///< Pitch where no via is near.
    bool                        m_uniform;  ///< One pitch throughout.
    bool                        m_settled;  ///< The spreads settled (or no spreads asked).
    int                         m_laneGap;
    bool                        m_laneGapRaised;
    double                      m_ramp;     ///< A spread's ramp length along a straight.
    double                      m_viaReach; ///< A spread's flat reach past its vias.
    std::vector<SPREAD>         m_spreads;
    std::vector<SPAN>           m_spreadBlocked;   ///< Found blocked only once spread.
    double                      m_radius;
    double                      m_length;
    double                      m_runway;
    double                      m_lead;
    double                      m_step;     ///< Finest obstacle resolution along the spine.
    mutable int                 m_probes;

    PATH                        m_sp;       ///< The rounded spine.
    bool                        m_ignoreObstacles;   ///< Windows: on the straights regardless.
    double                      m_overrun;  ///< More spine the stages need, when they do.
    double                      m_crossingUsed = 0.9;  ///< The windows' crossing slope.

    /// The windows may stand on corners (windowFrom()): false while the layout tries the
    /// straights alone.
    mutable bool                m_windowsOnCorners = true;
    std::vector<VECTOR2I>       m_roundedSpine;
    std::vector<VECTOR2I>       m_deflectedSpine;
    std::vector<DEFLECTION>     m_deflections;

    std::vector<SPAN>           m_straights;      ///< Straight stretches of the rounded spine.

    std::vector<SPAN>           m_blockedFront;
    std::vector<SPAN>           m_blockedBack;
    std::vector<SPAN>           m_underpasses;
    std::vector<PROBLEM>        m_problems;

    std::vector<WINDOW>         m_windows;
    std::vector<WINDOW>         m_baseWindows;
    std::vector<NUDGE_NOTE>     m_nudgeNotes;
    std::vector<RUN>            m_runs;

    /// Arcs: per net, its body's track pieces (the stretches between vias) as laneArcs(), in
    /// order, for arcify().
    std::map<int, std::vector<SHAPE_LINE_CHAIN>> m_bodyArcs;

    /// Arcs: m_bodyArcs measured (trackCopper()), per net and body piece; built when asked.
    mutable std::map<std::pair<int, size_t>, std::unique_ptr<BRAID_ARCS::STROKES>> m_bodyStrokes;

    // Milestone 8: the fans
    double                      m_trim[2] = { 0.0, 0.0 };
    bool                        m_cramped[2] = { false, false };
    bool                        m_roomTrim[2] = { false, false };   ///< Cut back further than
                                                                     ///< clear of the pads
    std::vector<FAN_GAP>        m_fanGaps;
    bool                        m_fanReused[2] = { false, false };
    int                         m_viaFanRows[2] = { 0, 0 };
    bool                        m_direct = false;
    DIRECT_WHY                  m_directWhy;
    int                         m_altViaFanRows[2] = { 0, 0 };
    int                         m_fanProbes = 0;

    /// What each end's fan was built from, and what it gave: for PARAMS::m_previous.
    size_t                                      m_fanKey[2] = { 0, 0 };
    std::vector<std::pair<int, std::vector<PIECE>>> m_fanPieces[2];   ///< Per net, lane first.
    std::vector<std::pair<int, FAN_HOW>>            m_fanHow[2];

    /// Every input of each end's fan as it was built, the reach and the exact origin too.
    size_t                                      m_fanExact[2] = { 0, 0 };

    /**
     * The fans of the other build made for the same spine (the lanes tight or spread at the
     * ends), kept so the next bundle finds both: a drag whose bundle is built twice per frame
     * would otherwise build one of its fans afresh every frame.  Taken only when every input is
     * the same (m_fanExact).
     */
    size_t                                          m_altFanExact[2] = { 0, 0 };
    std::vector<std::pair<int, std::vector<PIECE>>> m_altFanPieces[2];
    std::vector<std::pair<int, FAN_HOW>>            m_altFanHow[2];

    // Peel-offs
    bool                                 m_peelOn = false;     ///< Some net leaves by a side.
    std::map<int, BRAID_EXITS::SIDE>     m_sides;              ///< Per net, from the spine drawn.
    std::vector<PAD_END>                 m_sidePads;           ///< End pads of those leaving.
    std::vector<EXIT>                    m_exits;
    std::vector<BRAID_EXITS::PROBLEM>    m_exitProblems;
    std::map<int, double>                m_probeGone;          ///< Probes see a net up to here.
    std::map<int, double>                m_pushes;             ///< Exits moved past underpasses.
    double                               m_peelLength = 0.0;
    bool                                 m_stagesFirstFit = false;
};

} // namespace PNS

#endif // __PNS_BRAID_BUNDLE_H
