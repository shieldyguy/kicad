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

#ifndef __PNS_BRAID_EXITS_H
#define __PNS_BRAID_EXITS_H

#include <map>
#include <optional>
#include <vector>

#include <math/vector2d.h>

namespace PNS {

/**
 * Peel-offs, the topology half: where along the spine each net of a braid bundle leaves it,
 * from which side, and what that asks of the lane order.  A port of braid-router's
 * preferredExits, ranked, sideOrder, targetOrder, wantedPos and placeExits (src/model.ts), as
 * its two-layer model (layeredPlan) uses them.
 *
 * Pure: std and KiCad's vector types only, no board, no router, so it runs headless.  Lengths
 * are in whatever unit the spine is in; PARAMS::Prototype() gives the prototype's pixels.
 *
 * Sides.  The spine runs from the start (the source part) to its last point.  At arclength s
 * it has a unit tangent t and the normal n = ( t.y, -t.x ).  Lane 0 of the start order is on
 * the -n edge of the bundle: LEFT is that edge, RIGHT the far one, END rides to the spine's
 * last point and fans out there (the behaviour before peel-offs).
 *
 * How a net leaves.
 *   Preferred  near where the spine passes closest to its destination, a little before it
 *              (by m_lead times the distance) so the trace has room to turn.  Farther pads
 *              leave earlier, so their traces nest outside nearer ones.  A destination ahead
 *              of the spine's end rides to the END; one off to the side of the end peels just
 *              before it.
 *   Rank       same-side exits leave in rank order, rank 0 first and from the outermost lane.
 *              Exits far apart go in spine order; exits within m_cluster of each other are
 *              swept by angle around their mean exit point, most backward-and-outward first,
 *              so fans from nearly the same place do not cross.
 *   Target     the lane order the bundle must reach: LEFT exits by rank, then END nets swept
 *              by angle around the end, then RIGHT exits by rank reversed.  In that order every
 *              side exit is outermost on its side when it leaves (earliest outermost).
 *   Placed     Place(): each net waits for its runway (need, from BRAID_PLAN: the last stage
 *              that moves it must end m_exitMargin before it leaves), takes the user's nudge
 *              (NET::m_peel), and never passes a same-side exit that leaves before it: the
 *              next one goes at least m_peelLength later.  Clamped to
 *              [ m_exitMin, length - m_endMargin ].
 *   Due        the exits placed with no runway; it orders BRAID_PLAN's stages (groups with
 *              the soonest-leaving net go first).
 *
 * Conflicts are resolved, never hidden:
 *   - two nets on the same side never share a place: the later-ranked one moves on by
 *     m_peelLength (CROWDED when the end of the spine leaves no room);
 *   - nets on opposite sides may leave at the same place;
 *   - a net leaves only from the outside: at its exit, every net still in the bundle on its
 *     side must already have left.  The target order makes that true once the stages are
 *     done, and need pushes exits past the stages; what still fails is INSIDE, naming the
 *     nets outside it.  Nothing is reordered silently.
 *
 * Stretches.  Between consecutive breakpoints (the spine's ends, each stage window's ends and
 * each side exit) the set of nets in the bundle and their order is constant, or (inside a
 * stage window) moving from one order to the next.  STRETCH::m_from and m_to are those orders
 * with the nets that already left removed: the bundle narrows.  The prototype keeps every
 * lane where it was after a net leaves (its body never narrows); here the compact order is
 * the result and the geometry chooses whether to close ranks.
 *
 * ---- For the geometry half (drawing the peel-offs) ----
 *
 * Built from BRAID_PLAN::Schedule() (or BRAID_EXITS alone when nothing crosses):
 *   - Stretches(): for each [ m_s0, m_s1 ), the nets in the bundle, in lane order.  A stretch
 *     with m_stage >= 0 lies in that stage's window: lanes move from m_from to m_to there
 *     (BRAID_PLAN::Orders() has the same orders with every net, for the full-width lanes).
 *     Lane offsets across the bundle are ( i - ( count - 1 ) / 2 ) * pitch for index i of a
 *     stretch's order of count nets, if the body closes ranks around the spine; or keep each
 *     net's full-width offset ( slot - ( N - 1 ) / 2 ) * pitch (the prototype) and let the
 *     body's outline shrink on the side nets left from.
 *   - Each side exit: EXIT::m_s is where the peel starts, on the spine; EXIT::m_side the
 *     edge it leaves from; it is the outermost net of its side in the stretch just before
 *     m_s (CheckOutside() proves it, problems otherwise).  Same-side exits are at least
 *     m_peelLength apart, so a peel may take up to that much spine to turn outward before the
 *     next net on that side starts its own.  The fan from ( spine point at m_s, offset to the
 *     net's lane ) to NET::m_dest leaves outward and forward, or backward when the pad lies
 *     behind m_s (wantedPos sends a net past its pad when its runway ends later).
 *     The prototype's fan (model.ts fanout, leaveDir): a cubic from the lane point leaving
 *     along normalize( 0.9 t + 0.75 side n ), or normalize( -0.35 t + side n ) when the pad is
 *     behind, control arms min( 60, max( 8, 0.3 * distance ) ) px at both ends, the pad end
 *     arriving along NET::m_facing when given.
 *   - Narrowing: after a peel the remaining nets may close ranks over the next stretch toward
 *     the side the net left from (with the body centred on the spine, every remaining lane
 *     moves pitch / 2 per peel); a smooth step over m_peelLength keeps spacing.  Or keep the
 *     prototype's fixed lanes and let the body's outline step in.  Either way the stretches'
 *     sets are what is in the bundle.
 *   - Stage windows: LayoutStages() is the prototype's packing only.  The bundle's own stage
 *     layout (no-via zones, locked copper, underpasses, the curved spine) should hand its
 *     windows, in stage order, to BRAID_PLAN::Schedule(), then redo the layout if a LATE or
 *     PAST_END comes back.  The stage that moves a peeling net must end m_exitMargin before
 *     its exit; Need() says where.
 *   - Override: the prototype's peel handle sits side * ( half bundle width + 10 px ) off the
 *     spine at the exit; a drag varies NET::m_peel (within +-220 px, main.tsx peelSpec) until
 *     the handle follows the pointer.  Place() then keeps same-side order, so a nudge past the
 *     next same-side exit takes that one along.
 *   - END exits ride to the spine's last point in the target order filtered to END nets, as
 *     today: the end fan is unchanged, it just carries fewer nets.
 *   - Lane 0 here is the start order's first net on the -n edge; map LEFT/RIGHT to the
 *     bundle's own lane numbering if it runs the other way.
 *   - Problems(): INSIDE, LATE, CROWDED and PAST_END for the panel and the probes; a drawn
 *     peel that is INSIDE would cross the nets outside it.
 */
class BRAID_EXITS
{
public:
    enum class SIDE
    {
        LEFT = -1,  ///< The lane-0 edge, -n.
        END = 0,    ///< Rides to the end of the spine.
        RIGHT = 1   ///< The far edge, +n.
    };

    static const char* SideName( SIDE aSide );

    /// The lengths behind the placement; Prototype() is braid-router's pixels.
    struct PARAMS
    {
        double m_exitMin = 44.0;     ///< Earliest a net may leave (EXIT_MIN).
        double m_endMargin = 6.0;    ///< A side exit leaves at least this far before the end.
        double m_endZone = 4.0;      ///< Closest approach this near the end counts as the end.
        double m_aheadRatio = 0.7;   ///< At the end: ahead / |across| above this rides to END.
        double m_lead = 0.55;        ///< Leave this many destination distances early.
        double m_endLead = 0.45;     ///< The same, for a side exit at the end.
        double m_peelLength = 14.0;  ///< Same-side exits at least this far apart (EXIT_GAP).
        double m_cluster = 50.0;     ///< Same-side exits nearer than this are swept by angle.
        double m_exitMargin = 8.0;   ///< A stage ends at least this far before a net it moves
                                     ///< leaves (EXIT_MARGIN).
        bool   m_pushForRunway = true;  ///< Place() moves an exit later to make its runway;
                                        ///< when false a short runway is reported LATE.

        static PARAMS Prototype();

        /**
         * The prototype's lengths scaled from its 11 px pitch to aPitch, with the length a
         * single-net peel needs (the prototype's 14 px) as aPeelLength.
         */
        static PARAMS ForPitch( double aPitch, double aPeelLength );
    };

    /// The spine as a polyline from the start to the end of the bundle.
    struct SPINE
    {
        std::vector<VECTOR2D> m_points;
        std::vector<double>   m_arc;       ///< Arclength at each point; empty: chord lengths.
        std::vector<VECTOR2D> m_tangents;  ///< Unit tangent at each point; empty: central
                                           ///< differences.
    };

    /// One net of the bundle and where it goes.
    struct NET
    {
        int                     m_net = -1;
        VECTOR2D                m_dest;            ///< The pad it lands on.
        std::optional<VECTOR2D> m_facing;          ///< Direction the trace arrives in, if known:
                                                   ///< for the fan, unused here.
        bool                    m_eitherLayer = false;  ///< Takes a trace on either layer
                                                        ///< (through-hole): BRAID_PLAN::ViaCount.
        double                  m_peel = 0.0;      ///< The user's nudge of its exit along the
                                                   ///< spine (the prototype's state.peel).

        /**
         * The side it leaves by, when the caller decides: END rides to the end whatever its
         * pad (the user dragged its exit there), LEFT or RIGHT leave by that edge (the side
         * worked out on another spine, kept).  Unset: from where its pad lies.
         */
        std::optional<SIDE>     m_side;
    };

    struct EXIT
    {
        int    m_net = -1;
        SIDE   m_side = SIDE::END;
        double m_s = 0.0;      ///< Where it leaves (the spine's length for END).
        double m_pref = 0.0;   ///< Where it would like to leave.
        double m_close = 0.0;  ///< Arclength of the spine point nearest its destination,
        double m_dist = 0.0;   ///< and the distance from there.
        int    m_rank = 0;     ///< Among same-side exits, 0 leaves first.
    };

    /// A stretch of the spine over which the stage windows apply.
    struct WINDOW
    {
        double m_s0 = 0.0;
        double m_s1 = 0.0;
    };

    struct STRETCH
    {
        double           m_s0 = 0.0;
        double           m_s1 = 0.0;
        int              m_stage = -1;  ///< The stage whose window this is in, or -1.
        std::vector<int> m_from;        ///< Nets in the bundle, lane order at m_s0.
        std::vector<int> m_to;          ///< And at m_s1 (equal to m_from outside a stage).
    };

    enum class PROBLEM_KIND
    {
        INSIDE,    ///< A net would leave from inside the bundle (m_outside are in the way).
        LATE,      ///< A net leaves before its runway ends (m_by short of it).
        CROWDED,   ///< Two same-side exits closer than m_peelLength (m_by short).
        PAST_END   ///< The last stage ends within m_exitMargin of the end (m_stage, m_by).
    };

    static const char* ProblemName( PROBLEM_KIND aKind );

    struct PROBLEM
    {
        PROBLEM_KIND     m_kind = PROBLEM_KIND::INSIDE;
        int              m_net = -1;
        int              m_stage = -1;
        double           m_s = 0.0;    ///< Where on the spine.
        double           m_by = 0.0;   ///< How much arclength is missing.
        std::vector<int> m_outside;    ///< INSIDE: nets between it and its edge.
    };

    /// A point on the spine with its unit tangent and normal.
    struct FRAME
    {
        VECTOR2D m_p;
        VECTOR2D m_t;
        VECTOR2D m_n;
    };

    /**
     * @param aSpine the bundle's spine.
     * @param aNets the bundle's nets in start-lane order.
     */
    BRAID_EXITS( const SPINE& aSpine, const std::vector<NET>& aNets, const PARAMS& aParams );

    /// With PARAMS::Prototype().
    BRAID_EXITS( const SPINE& aSpine, const std::vector<NET>& aNets );

    /// False for a spine of under two points or zero length, or repeated nets.
    bool IsValid() const { return m_valid; }

    double Length() const { return m_length; }
    const PARAMS& Params() const { return m_params; }
    const std::vector<int>& StartOrder() const { return m_start; }
    const NET* Net( int aNet ) const;

    /// The spine at arclength aS, clamped to its ends.
    FRAME At( double aS ) const;

    /// Preferred exits (EXIT::m_s = m_pref), one per net, by net number.
    const std::vector<EXIT>& Preferred() const { return m_pref; }
    const EXIT* PreferredExit( int aNet ) const;

    /// Same-side nets in the order they leave, outermost first.
    std::vector<int> SideOrder( SIDE aSide ) const;

    /// The lane order the bundle must reach (the prototype's targetOrder).
    const std::vector<int>& TargetOrder() const { return m_target; }

    /// Exits placed with no runway, by net number: what Due() reads.
    const std::vector<EXIT>& Early() const { return m_early; }

    /// Per net, where it leaves with no runway (END nets: the spine's length), for BRAID_PLAN.
    const std::map<int, double>& Due() const { return m_due; }

    /**
     * Where a net would like to leave given its runway (the prototype's wantedPos): its
     * preference, or past its pad when the runway ends after the closest approach.
     */
    double WantedPos( const EXIT& aExit, double aNeed ) const;

    /// Exits placed with a runway per net (missing: 0), by net number (the prototype's placeExits).
    std::vector<EXIT> Place( const std::map<int, double>& aNeed ) const;

    /// The narrowing bundle with the early exits, as if it were in target order from the start.
    const std::vector<STRETCH>& Stretches() const { return m_stretches; }

    /// CROWDED and INSIDE for the early exits.
    const std::vector<PROBLEM>& Problems() const { return m_problems; }

    /**
     * The stretches of a bundle over [ 0, aLength ]: lane orders aOrders[k] before stage
     * window k and aOrders[k + 1] after it (aOrders has aWindows.size() + 1 rows, the
     * windows in stage order and increasing), less the nets whose side exit is behind.
     */
    static std::vector<STRETCH> BuildStretches( double aLength,
                                                const std::vector<std::vector<int>>& aOrders,
                                                const std::vector<WINDOW>& aWindows,
                                                const std::vector<EXIT>& aExits );

    /// INSIDE for each side exit that is not outermost on its side where it leaves.
    static std::vector<PROBLEM> CheckOutside( const std::vector<STRETCH>& aStretches,
                                              const std::vector<EXIT>& aExits );

    /// CROWDED for consecutive same-side exits closer than aGap.
    static std::vector<PROBLEM> CheckCrowded( const std::vector<EXIT>& aExits, double aGap );

    /// The stretch holding aS ([ m_s0, m_s1 ), the last one includes its end), or nullptr.
    static const STRETCH* StretchAt( const std::vector<STRETCH>& aStretches, double aS );

private:
    void preferredExits();
    void rank( std::vector<EXIT>& aExits ) const;
    int  index( int aNet ) const;

    bool                  m_valid;
    PARAMS                m_params;
    std::vector<VECTOR2D> m_points;
    std::vector<double>   m_arc;
    std::vector<VECTOR2D> m_tangents;
    double                m_length;
    std::vector<int>      m_start;
    std::vector<NET>      m_nets;     ///< By net number.
    std::map<int, int>    m_index;    ///< Net to its index in m_nets, m_pref, m_early.
    std::vector<EXIT>     m_pref;
    std::vector<EXIT>     m_early;
    std::vector<int>      m_target;
    std::map<int, double> m_due;
    std::vector<STRETCH>  m_stretches;
    std::vector<PROBLEM>  m_problems;
};

} // namespace PNS

#endif // __PNS_BRAID_EXITS_H
