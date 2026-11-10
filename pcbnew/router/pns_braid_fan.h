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

#ifndef __PNS_BRAID_FAN_H
#define __PNS_BRAID_FAN_H

#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <vector>

#include <geometry/seg.h>
#include <math/box2.h>
#include <math/vector2d.h>

#include "pns_braid_bundle.h"

namespace PNS {

/**
 * The fan at one end of a braid bundle (milestone 8): per net, the pieces from its lane's end
 * on the body to its pad.
 *
 * Pure, as BRAID_BUNDLE: nets are ints, the board comes in through the bundle's callbacks.
 *
 * The lane order at an end is the pads' order across the spine there, so a fan without crossings
 * exists.  The frame is the bundle's at that end: a, out of the body toward the pads, and n
 * across it.  Every piece leaves its pad along the pad's long axis, toward the bundle (a square
 * or round pad: straight toward the body), at least a track and its clearance clear of the
 * pad's copper (its exit point), and joins its lane's end, in one of two styles
 * (BRAID_FAN_PARAMS::m_style):
 *
 *   Curved (the default) in the language of the body: no corners, curves drawn as chords turning
 *   at most m_arcStep each, no bend tighter than m_minRadius.  The pads that go in one way are
 *   a row, and the fan to them a delta: a centre curve (a cubic tangent to a at the body's end
 *   and to the pads' way in at the row) and every net's piece an offset of it, mitred at each
 *   chord as the body's lanes are offsets of its spine, the offset blending by a smoothstep
 *   from its lane's to its pad's.  Nets turning together turn on concentric curves; nets
 *   shifting sideways spread as they go, as the body's spreads do; each piece is tangent to its
 *   lane and to its pad's run.  A net the delta does not serve (its pad off the row, the delta
 *   too cramped for the radius, the steepest angle or the spacing, or its piece not clean)
 *   gets its own curve, out of its lane for a stagger s and then a cubic to its exit point.
 *
 *   Staircase (milestone 8): runs out of its lane's end along a for a stagger s, and joins the
 *   exit point by one 45 degree diagonal (in the bundle's frame).
 *
 * Nets turning the same way are taken in the order of that way (the one furthest along it
 * first), each net's stagger the smallest, from the last one's on, that keeps its piece clear;
 * so diagonals run parallel and turn in a staircase.  Every candidate is checked by geometry
 * against every other net's copper (the body near the end, the fan pieces placed, the bundle's
 * pads, and a short reserved stub out of each lane end and pad not yet reached) and then against
 * the board by the probes.  When the construction does not come clean the fan tries, in turn:
 * other shapes on the same layer (straight on, square, direct, and other staggers; curved, their
 * corners rounded to the largest radius that fits, never below the minimum); a hop to the
 * other layer (a via near the pad for a pad on the other layer only, else a via out of the lane
 * and a run on the other layer, landing on a through-hole pad there or surfacing by a via near
 * it); a walk around (PARAMS::m_fanWalk).  What still fails is left out, after one more go
 * with the nets left out placed first (a neighbour that took another shape may have crowded
 * them out); the better of the two goes.
 */
class BRAID_FAN
{
public:
    using PIECE = BRAID_BUNDLE::PIECE;
    using PAD_END = BRAID_BUNDLE::PAD_END;
    using COPPER = BRAID_BUNDLE::COPPER;
    using FAN_HOW = BRAID_BUNDLE::FAN_HOW;

    /// What one net needs at this end.
    struct NET_END
    {
        int      m_net = -1;
        VECTOR2I m_lane;        ///< Its lane's end on the body.
        int      m_layer = 0;   ///< The layer it arrives on there.
        PAD_END  m_pad;
    };

    struct RESULT
    {
        int                m_net = -1;
        FAN_HOW            m_how = FAN_HOW::NONE;
        std::vector<PIECE> m_pieces;   ///< Lane first, pad last; empty when left out.
    };

    /**
     * @param aParams the bundle's parameters: sizes, layers, probes.
     * @param aOrigin the spine's end point at this end of the body.
     * @param aOut unit, out of the body at this end toward the pads.
     */
    BRAID_FAN( const BRAID_BUNDLE::PARAMS& aParams, const VECTOR2D& aOrigin, const VECTOR2D& aOut );

    /// The bundle's copper of other nets near this end, kept clear of.
    void AddCopper( const COPPER& aCopper ) { m_copper.push_back( aCopper ); }

    /// Every bundle pad, both ends: kept clear of by other nets' pieces.
    void AddPad( const PAD_END& aPad ) { m_pads.push_back( aPad ); }

    /**
     * How far a fan reaches.  A pad further than aReach from its lane's end is a long way across
     * the board, not a fan: it gets the construction and the direct piece only, no other
     * shapes, hops or walk, which over that distance would cost more than a frame.  Unlimited
     * by default.
     */
    void SetReach( double aReach ) { m_reach = aReach; }

    /**
     * Keep every piece inside aRegion: the copper the fan is given (AddCopper()) is what lies
     * in it, so a piece outside could cross copper it was never shown.  Unbounded by default.
     */
    void SetRegion( const BOX2I& aRegion ) { m_region = aRegion; }

    /// At most this many walks around (PARAMS::m_fanWalk) per Build(); each costs milliseconds.
    static constexpr int MAX_WALKS = 1;

    /// Build every net's piece, in the order of aNets in the result.
    std::vector<RESULT> Build( const std::vector<NET_END>& aNets );

    /**
     * Would aPieces of net aNet come clean: clear of the copper and pads given, of what was
     * placed, and of the board (the probes)?  For copper a caller adds to a fan's pieces.
     */
    bool Clear( const std::vector<PIECE>& aPieces, int aNet ) { return clear( aPieces, aNet ); }

    /// Board probes made.
    int Probes() const { return m_probes; }

    /// Curved: nets the last Build() reached only by the staircase's shapes (m_sharpFallback).
    int SharpFallbacks() const { return m_sharp; }

    /// Distance from aSeg to aPad's copper; 0 when they touch.
    static double PadDistance( const PAD_END& aPad, const SEG& aSeg );

    /// How far aPad's copper reaches from its centre along unit aDir.
    static double PadExtent( const PAD_END& aPad, const VECTOR2D& aDir );

    /// The direction a track leaves aPad in toward aToward: its long axis, else straight.
    static VECTOR2D ExitOf( const PAD_END& aPad, const VECTOR2D& aToward, const VECTOR2D& aOut );

    /// The tightest bend a curved fan track takes for aParams (BRAID_FAN_PARAMS::m_minRadius).
    static double MinRadius( const BRAID_BUNDLE::PARAMS& aParams );

    /**
     * A curved fan's delta: from aOrigin, leaving along unit aOut, to aEnd, arriving along unit
     * aIn, the centre curve; per net, its offset from it at aOrigin (aLanes, across aOut, left
     * positive) and at aEnd (aPads, across aIn).  Per net, the chords of its piece from its
     * lane's end to the row, or none where the piece would bend tighter than aMinRadius, run
     * steeper across the centre than aFan.m_maxAngle or turn back on it.
     */
    static std::vector<std::vector<VECTOR2D>> DeltaCurves( const BRAID_FAN_PARAMS& aFan,
                                                           double aMinRadius,
                                                           const VECTOR2D& aOrigin,
                                                           const VECTOR2D& aOut,
                                                           const VECTOR2D& aEnd,
                                                           const VECTOR2D& aIn,
                                                           const std::vector<double>& aLanes,
                                                           const std::vector<double>& aPads );

    /**
     * How far ahead of the body's end a row of pads straight ahead must have its exit points for
     * a clean curved delta to it: lanes at offsets aLanes (in order across the end), their pads'
     * exit points at aPads across the same line.  Every net keeps the minimum radius and the
     * steepest angle, neighbours the spacing.  The largest double when no depth does (pads out of
     * the lanes' order, or closer than the spacing).
     */
    static double DeltaDepth( const BRAID_BUNDLE::PARAMS& aParams,
                              const std::vector<double>& aLanes, const std::vector<double>& aPads );

private:
    struct LAID
    {
        int                m_net;
        std::vector<PIECE> m_pieces;
    };

    bool trackClear( const SEG& aSeg, int aLayer, int aNet );
    bool viaClear( const VECTOR2I& aPos, int aNet );
    bool clear( const std::vector<PIECE>& aPieces, int aNet );
    bool geometryClear( const std::vector<PIECE>& aPieces, int aNet ) const;

    /// A track piece on aLayer through aPts (grid points, duplicates and straight-through
    /// vertices dropped); nullopt for fewer than two distinct points.
    static std::optional<PIECE> track( const std::vector<VECTOR2D>& aPts, int aLayer );

    /**
     * From aFrom: out along a for aS, then along aDir until the ray out of aPad along aExit
     * (beyond aTmin from the pad's centre), then into the pad.  nullopt when they do not meet.
     */
    std::optional<std::vector<VECTOR2D>> shaped( const VECTOR2D& aFrom, double aS,
                                                 const VECTOR2D& aDir, const VECTOR2D& aPad,
                                                 const VECTOR2D& aExit, double aTmin ) const;

    /**
     * Curved: from aFrom, out along a for aS, then a cubic to the exit point aTmin out of aPad
     * along aExit, tangent at both ends, then into the pad.  nullopt when it would bend tighter
     * than the minimum radius or the exit point is not ahead.
     */
    std::optional<std::vector<VECTOR2D>> curve( const VECTOR2D& aFrom, double aS,
                                                const VECTOR2D& aPad, const VECTOR2D& aExit,
                                                double aTmin ) const;

    /**
     * aPts with every corner rounded (BRAID_FAN_PARAMS::m_cornerRadii), the last segment's
     * aKeep before its end left straight; nullopt when a corner has no room for the minimum
     * radius.
     */
    std::optional<std::vector<VECTOR2D>> rounded( const std::vector<VECTOR2D>& aPts,
                                                  double aKeep ) const;

    /// Curved: the delta's piece for each net it serves (m_deltaPaths).
    void planDelta( const std::vector<NET_END>& aNets );

public:
    /**
     * The via fan (BRAID_FAN_PARAMS::m_viaFan): per net of aNets that cannot reach its pad on
     * the layer it arrives on, its via spots, best first: the via fan's pattern that fits the
     * board best, then the other patterns' spots, then the escape spots around its pad.
     *
     * A pattern is K rows across the way out (K = 1 to m_viaFanRows), the nets in their pads'
     * order across, net i in row (i + phase) mod K, each via as near its pad's column as the
     * spacing allows (the least total shift).  One row keeps a via pitch between neighbours;
     * more rows a zig-zag: neighbours half a channel apart across (a via, a track between two
     * vias, their clearances), so that every track runs straight between the vias of the rows
     * it passes, on the bundle's layer toward the body and on the pad's toward the pads, and
     * rows far enough apart that neighbours in two rows keep the via pitch.  The rows stand as
     * near the pads as their faces allow, else further back (m_viaFanShifts).  Each pattern is
     * scored by its vias clear of the pads, the bundle's copper and (probed) the board, and of
     * their straight tracks into their pads; the best is taken (fewer rows, nearer the pads,
     * on a tie).
     */
    std::map<int, std::vector<VECTOR2D>> PlanVias( const std::vector<NET_END>& aNets );

    /// The via fan's pattern taken by the last PlanVias(): rows, and how many vias fit in it.
    int ViaFanRows() const { return m_viaFanRows; }
    int ViaFanFits() const { return m_viaFanFits; }

    /**
     * Escape spots for a via of aPad's net beside it: around its copper, between its
     * neighbours (the dog-bone), toward the body first; none closer to its centre than its
     * copper and the via allow (the pad itself only with BRAID_FAN_PARAMS::m_viaInPad, last).
     */
    std::vector<VECTOR2D> EscapeSpots( const PAD_END& aPad ) const;

    /// The least distance between two vias' centres: their copper's clearance and their holes'.
    double ViaPitch() const;

private:
    /// The layer net aNet's pad is reached on from a via: the other bundle layer, or the pad's
    /// own (PAD_END::m_ownLayer); -1 for none.
    int viaLayerOf( const NET_END& aNet ) const;

    /// Differential pairs (PARAMS::m_pairs) one of which hops: the other through the other
    /// layer too, when it can.
    void keepPairsTogether( const std::vector<NET_END>& aNets, std::vector<RESULT>& aResults );

    /// What is kept free for aNet until it is placed: a stub out of its lane's end, and one
    /// out of its pad on each layer the pad is on.
    std::vector<COPPER> stubsOf( const NET_END& aNet ) const;

    /// Could a via of aNet stand at aPos: clear of the pads, the bundle's copper (geometry) and
    /// the board (a probe)?
    bool viaSpotClear( const VECTOR2D& aPos, const NET_END& aNet );

    /// From a via at aVia on aLayer into aNet's pad: the straight track first, then curves
    /// leaving the via any way; each with the via, clean.  Empty when none is.
    std::vector<PIECE> viaIntoPad( const VECTOR2D& aVia, int aLayer, const NET_END& aNet );

    std::map<int, std::vector<VECTOR2D>> m_viaSpots;   ///< Per net, from PlanVias().
    std::map<int, std::vector<VECTOR2D>> m_viaDelta;   ///< Per net, the via fan's curve from
                                                       ///< its lane to its planned via.
    std::map<int, std::vector<VECTOR2D>> m_upSpots;   ///< Per net escaping through the other
                                                      ///< layer: its via near its pad.
    const std::set<int>*                 m_escapeNets = nullptr;   ///< PlanVias() for these.
    bool                                 m_diving = false;   ///< PlanVias(): their dive vias.
    bool                                 m_escaping = false;   ///< place(): through the other
                                                               ///< layer only.
    std::map<int, std::vector<VECTOR2D>> m_diveSpots;   ///< Per escaping net: its dive via.
    std::map<int, std::vector<VECTOR2D>> m_diveDelta;   ///< And its curve from its lane.
    std::set<int>                        m_viaReserved;   ///< Nets whose first spot fits:
                                                          ///< kept free until they are placed.
    bool                                 m_hopsFirst = false;   ///< Out of the lanes' ends
                                                                ///< before the vias near pads.
    bool                                 m_exitLineOnly = false;   ///< Vias near pads along
                                                                   ///< their ways out only.
    int                                  m_viaFanRows = 0;
    int                                  m_viaFanFits = 0;

    bool curved() const { return m_fan.m_style == BRAID_FAN_PARAMS::STYLE::CURVED; }

    struct FAN_PATH
    {
        std::vector<VECTOR2D> m_pts;
        bool                  m_primary;   ///< The construction: the curve, or the 45 degree
                                           ///< turn (or straight in line).
        double                m_stagger;   ///< How far it runs out of the lane before turning.
    };

    /// Candidate paths from aFrom to aTarget on one layer, best first; aFromVia, aFrom is a via
    /// (a curve may leave it any way).
    std::vector<FAN_PATH> paths( const VECTOR2D& aFrom, const VECTOR2D& aTarget,
                                  const VECTOR2D& aExit, double aTmin, double aSFirst,
                                  bool aPrimaryOnly, bool aFromVia = false ) const;

    /**
     * As paths(), handing each candidate to aVisit as soon as it is drawn, the next drawn only
     * while aVisit returns false.  True when aVisit took one.
     */
    bool visitPaths( const VECTOR2D& aFrom, const VECTOR2D& aTarget, const VECTOR2D& aExit,
                     double aTmin, double aSFirst, bool aPrimaryOnly, bool aFromVia,
                     const std::function<bool( FAN_PATH& )>& aVisit ) const;

    RESULT place( const NET_END& aNet, double& aStagger );

    /// One go at every net, those in aFirst before the rest.
    std::vector<RESULT> attempt( const std::vector<NET_END>& aNets, const std::set<int>& aFirst );

    BRAID_BUNDLE::PARAMS m_params;
    BRAID_FAN_PARAMS     m_fan;
    VECTOR2D             m_origin;
    VECTOR2D             m_a;          ///< Out of the body.
    VECTOR2D             m_n;          ///< Across it, left of m_a.
    int                  m_width;
    int                  m_clearance;
    int                  m_viaRadius;
    double               m_minRadius;  ///< The tightest bend of a curved piece.
    double               m_escape;     ///< How far a track runs out of its pad before turning.
    double               m_step;       ///< Stagger step.
    double               m_reach = std::numeric_limits<double>::max();
    int                  m_walks = 0;
    int                  m_sharp = 0;
    std::optional<BOX2I> m_region;
    int                  m_probes;

    std::vector<COPPER>  m_copper;     ///< The body's and the other end's, fixed.
    std::vector<PAD_END> m_pads;
    std::vector<LAID>  m_placed;     ///< This end's pieces so far.
    std::vector<COPPER>  m_reserved;   ///< Stubs of the nets not yet placed.

    std::map<int, std::vector<VECTOR2D>> m_deltaPaths;   ///< Curved: per net, the delta's piece.
};

} // namespace PNS

#endif // __PNS_BRAID_FAN_H
