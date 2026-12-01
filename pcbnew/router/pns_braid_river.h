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

#ifndef __PNS_BRAID_RIVER_H
#define __PNS_BRAID_RIVER_H

#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <geometry/seg.h>
#include <geometry/shape_line_chain.h>
#include <math/vector2d.h>

namespace PNS {

/**
 * A river: one braid that routes many nets along one spine, each net in the river only
 * between where it joins and where it leaves.  An experiment beside BRAID_PLAN / BRAID_EXITS /
 * BRAID_BUNDLE, sharing nothing with them but the arc fitting (BRAID_ARCS): the existing braid
 * keeps its behaviour, the river is asked for on its own.
 *
 * ---- The model: channel routing with curves ----
 *
 * The spine is a channel.  Arclength s runs along it; its normal n = ( -t.y, t.x ) points to
 * the RIGHT of the direction of travel as the board is seen on screen (y down).  The river has
 * W lanes, lane 0 on the LEFT edge (most -n), lane W - 1 on the RIGHT; lane k sits at offset
 * ( k - ( W - 1 ) / 2 ) * pitch from the spine.
 *
 * Every net's pads meet the river as CONTACTs: at the START (pads before the spine's start, a
 * connector the river leaves from), at the END, or beside it on the LEFT or RIGHT at an
 * arclength s.  A net's contacts in order of s are its join (the first), its taps (the middle
 * ones) and its leave (the last).  The net holds ONE lane for its whole interval [ s0, s1 ]:
 * lanes never move sideways, so the river never reorders and never needs stages.  What a stage
 * did (put nets in the order they leave) a dive does locally instead:
 *
 *   An event (join, tap or leave on a side) reaches its side by crossing every lane between
 *   its own and that edge that is in use at its s.  None in use: it is drawn on the front
 *   layer, a peel-in, a tap or a peel-off.  Some: it DIVES, a via in its lane, the other layer
 *   under the lanes outside it, and (unless its pad takes a trace on either layer) a via up
 *   beyond the river's edge: two vias, one for a through-hole pad.
 *
 *   The START nets reach their lanes through the start fan.  Read across the start, their
 *   lanes should rise; those in the longest rising subsequence fan on the front layer, the
 *   others on the back one (a via at the lane's start, another by the pad unless it is
 *   through-hole).  The back ones must rise among themselves too; the rest are UNRESOLVED.
 *   The END the same.
 *
 * So the plan is an interval colouring (lanes are colours) that minimises vias:
 *
 *   Width   a lane freed at s1 is taken again from s1 + m_reuseGap.  Intervals widened by that
 *           gap form an interval graph; colouring it greedily in order of s0 uses exactly its
 *           clique number of colours whichever free colour each net takes (the left-edge
 *           algorithm), so W = the greatest number of nets in the river at once (Density(),
 *           with the gap) and the lane choice is free to serve the vias.  m_extraLanes asks
 *           for more, to give the choice room.
 *   Greedy  nets in order of s0 (START nets first, across the start), each into the free lane
 *           costing the fewest vias for what is placed so far, ties to the lane its sides pull
 *           to (LEFT events toward lane 0, RIGHT toward W - 1, neither toward the middle).
 *           Twice: once with the START nets kept in their order across the start, once free
 *           (m_freeStartOrder); the cheaper wins.
 *   Improve moves of one net to another free lane, swaps of two nets' lanes and swaps of two
 *           whole lanes, while the vias drop (m_improveRounds rounds at most).  Swaps matter: a
 *           net nested inside another on the same side (joins later, leaves sooner) must be
 *           outside it, which no greedy in order of s0 can see.  It is a local search: no
 *           promise of the least vias (the problem is a colouring with side constraints).
 *
 * Each event costs a dive or not, however many lanes it crosses: crossing ten lanes on the
 * back layer costs what crossing one does, two vias.  That is why the river can be wide.
 *
 * Pure: nets are plain ints, contacts plain numbers, nothing here touches a board.
 */
class BRAID_RIVER
{
public:
    enum class SIDE
    {
        START,
        LEFT,
        RIGHT,
        END
    };

    static const char* SideName( SIDE aSide );

    /// Where one pad of a net meets the river.
    struct CONTACT
    {
        SIDE   m_side = SIDE::LEFT;
        double m_s = 0.0;            ///< Arclength (START: 0, END: the length, else beside).
        double m_across = 0.0;       ///< START / END: across the spine there (along n), which
                                     ///< orders the fan.  Unused beside.
        bool   m_eitherLayer = false;   ///< The pad takes a trace on either layer (through-hole).
        int    m_id = -1;            ///< The caller's, handed back in EVENT::m_contact.
    };

    struct NET
    {
        int                  m_net = -1;
        std::vector<CONTACT> m_contacts;
    };

    struct PARAMS
    {
        double m_reuseGap = 0.0;      ///< A lane freed at s is taken again only past s + this.
        int    m_extraLanes = 0;      ///< Lanes beyond the least.
        bool   m_freeStartOrder = true;   ///< START (END) nets may take lanes out of their order
                                          ///< across the start (end): their fan costs vias then.
        int    m_improveRounds = 30;
        int    m_unresolvedCost = 20;     ///< In vias, of an event no two layers can draw.

        /**
         * Lanes the board blocks: is the lane standing aSlot half pitches from the spine (lane
         * k of W stands at 2 k - ( W - 1 )) blocked anywhere in [ aS0, aS1 ]?  Optional.  With
         * it, a net goes only into lanes clear over its interval, widths up to
         * m_maxExtraLanes over the least are tried, and a net no lane takes is unplaced (RUN
         * m_lane -1, m_unplacedCost in the plan's cost).
         */
        std::function<bool( int aSlot, double aS0, double aS1 )> m_laneBlocked;
        int m_maxExtraLanes = 6;
        int m_unplacedCost = 1000;
    };

    enum class EVENT_KIND
    {
        JOIN,
        TAP,
        LEAVE
    };

    static const char* KindName( EVENT_KIND aKind );

    /// One contact of a net with the river, as planned.
    struct EVENT
    {
        int              m_net = -1;
        EVENT_KIND       m_kind = EVENT_KIND::JOIN;
        SIDE             m_side = SIDE::LEFT;
        double           m_s = 0.0;
        int              m_contact = -1;     ///< CONTACT::m_id.
        bool             m_dives = false;    ///< On the back layer between its lane and its side.
        bool             m_unresolved = false;   ///< A fan net crossing on both layers.
        int              m_vias = 0;
        std::vector<int> m_crossed;          ///< The nets it passes under.
    };

    /// One net in the river.
    struct RUN
    {
        int              m_net = -1;
        int              m_lane = -1;      ///< -1: unplaced (no lane free of the board).
        double           m_s0 = 0.0;
        double           m_s1 = 0.0;
        std::vector<int> m_events;           ///< Into Events(), join first, leave last.
    };

    /// The river between two breakpoints: who is in it.
    struct SECTION
    {
        double m_s0 = 0.0;
        double m_s1 = 0.0;
        int    m_count = 0;      ///< Nets in the river.
        int    m_lo = -1;        ///< The outermost lanes in use (-1 when empty).
        int    m_hi = -1;
    };

    BRAID_RIVER( const std::vector<NET>& aNets, double aLength, const PARAMS& aParams );

    /// False with no net of two contacts or more, or a non-positive length.
    bool IsValid() const { return m_valid; }

    double Length() const { return m_length; }

    /// Lanes the river has (W).
    int Width() const { return m_width; }

    /// The least it could have: most nets in the river at once, intervals as they are.
    int Density() const { return m_density; }

    /// The same with the reuse gap: what the left-edge colouring reaches.
    int GappedDensity() const { return m_gappedDensity; }

    const std::vector<RUN>&   Runs() const { return m_runs; }
    const RUN*                RunOf( int aNet ) const;
    const std::vector<EVENT>& Events() const { return m_events; }

    /// Nets of fewer than two contacts, left out.
    const std::vector<int>& Dropped() const { return m_dropped; }

    int ViaCount() const;
    int DiveCount() const;
    int UnresolvedCount() const;

    /// Nets no lane free of the board takes (RUN::m_lane -1).
    int UnplacedCount() const;

    /// Vias of the greedy colouring alone, before the improving moves.
    int GreedyVias() const { return m_greedyCost; }

    /// The river cut where nets join and leave.
    const std::vector<SECTION>& Sections() const { return m_sections; }

    /// Nets in the river at aS, in lane order.
    std::vector<int> NetsAt( double aS ) const;

    /// START (aEnd false) or END fan nets drawn on the back layer.
    const std::set<int>& BackFan( bool aEnd ) const { return aEnd ? m_backEnd : m_backStart; }

    /// The plan in words, for a status file.
    std::string Text() const;

private:
    struct ITEM
    {
        int                  m_net;
        double               m_s0;
        double               m_s1;
        std::vector<CONTACT> m_contacts;   ///< Join first, leave last.
        double               m_pull;       ///< -1 LEFT .. +1 RIGHT.
    };

    /// Greedy and improved lanes per item; aMonotoneStart: START nets in their order across.
    std::vector<int> solve( bool aMonotoneStart );

    /// Vias of an assignment (lane per item, -1 unplaced).  aDetail: fill m_events.
    int  cost( const std::vector<int>& aLane, bool aDetail );
    bool fits( const std::vector<int>& aLane, int aItem, int aLaneNo, int aIgnore = -1 ) const;
    int  fanCost( const std::vector<int>& aLane, bool aEnd, bool aDetail );

    bool                 m_valid = false;
    double               m_length = 0.0;
    PARAMS               m_params;
    std::vector<ITEM>    m_items;
    int                  m_width = 0;
    int                  m_density = 0;
    int                  m_gappedDensity = 0;
    int                  m_greedyCost = 0;
    int                  m_lastGreedy = 0;
    std::vector<RUN>     m_runs;
    std::vector<EVENT>   m_events;
    std::vector<int>     m_dropped;
    std::vector<SECTION> m_sections;
    std::set<int>        m_backStart;
    std::set<int>        m_backEnd;
    std::map<int, std::vector<int>> m_itemEvents;   ///< While detailing.
};


/**
 * The river's copper: a spine and the board's pads in, per net its tracks and vias out.
 *
 *   Spine   the user's vertices, each corner rounded on a circle of m_cornerRadius (at least
 *           half the river's width plus a pitch, so the innermost lane keeps a radius).  The
 *           lanes are offsets of it: on its arcs concentric arcs.
 *   Contacts each pad is projected on the rounded spine: s and its signed distance d, taken
 *           at its approach (2 mm out along the way a trace leaves it).  The start footprint's
 *           pads are START, the end's END; any other pad within m_reach is beside, LEFT for
 *           d < 0.  A peel-off (a leave or a tap) starts m_lead * |d| before its pad's s so its
 *           curve has room to turn; a peel-in lands as far past it.  Events on one side then
 *           stand in the order of their pads along the river (curves outside the river cross
 *           unless their ends on its edge keep their pads' order), at least m_eventGap apart.
 *           A net whose pads are all on one side within m_localLength of each other is LOCAL
 *           (not the river's), so is a net with a pad out of reach.  A net from one side to
 *           the other, its pads within m_crossLength along the river, is a CROSSING: no lane.
 *   Spacing dives stand a via pitch from each other and from their neighbours on their side;
 *           the plan says which events dive, the spacing moves them a little, and the plan is
 *           made again until the dives stay the same (a few rounds).
 *   Lanes   each net's lane from its s0 to its s1, its curve's chords through BRAID_ARCS.  At
 *           every via standing in a lane (a dive's, a back fan's) the gaps either side of it
 *           open by a bubble on a smoothstep and close again; two vias side by side open their
 *           gap twice.  The offsets are tabulated along the spine and opened further where the
 *           lanes slope (two lanes a pitch apart across the spine, sloping, are closer across
 *           themselves), so lanes keep the clearance everywhere.  The corners are rounded for
 *           the widest the table gets.
 *   Peels   a cubic from the lane point leaving along the lane to the pad, arriving along the
 *           pad's own axis (its outward direction) when that faces the river, else coming
 *           straight from the river.  Peel-ins the same reversed, taps the same as a peel-off
 *           with the lane going on through.
 *   Dives   the channel router's vertical layer: a via in the lane, a straight strip of the
 *           back layer across under the lanes outside it to beyond the river's edge, a via up,
 *           and a curve out to the pad leaving the edge square; to a through-hole pad it stays
 *           down.  Crossings the same from edge to edge, a via at each.
 *   Fans    START pads to the lanes' first points, curves with handles along the spine only
 *           (so fans in order stay nested whatever their reach across); the back fan nets on
 *           the back layer to a via at their lane's start.  END the same.  A fan net the two
 *           layers cannot order is left out at that end (a problem, "unresolved").
 *
 * Honest copper: nothing is drawn dirty.  Every piece is checked before it is kept, against the
 * board (the caller's probes, m_trackBlocked and m_viaBlocked: pads, holes, other copper,
 * keepouts, the edge, as the existing braid's are) and against the river's own copper of other
 * nets (by geometry, the clearance and the hole-to-hole gap).  Lanes are checked first; then
 * the fans, then the side events nearest the river first, crossings last.  Each event has
 * candidates in order of cost, and the first clean one is kept:
 *
 *   peel / tap   on the front layer, the curve's handles as asked, then shorter, then longer;
 *                else a stub out of the river to a via beyond its edge, the back layer to a via
 *                beside the pad (or to a through-hole pad itself), a stub up into the pad.
 *   dive         the strip under the lanes, the via up and the front curve (handles varied);
 *                else the strip and the back layer on to beside the pad, as above.
 *   fan          the front curve, handles varied; a back fan net on the back layer to a via
 *                beside its pad (or the pad).
 *   crossing     the strip and a curve each side, front then back.
 *
 * Two curves of one side that would cross outside the river are a crossing the plan cannot
 * see: the second to be checked finds the first in its way and takes the back layer (a dive
 * outside the river).  An event none of whose candidates is clean is left out: a tap alone
 * (the net keeps its other pads), a join or a leave with its whole net, its reason recorded
 * (NET_RESULT::m_why).  Nets left out are taken out of the plan and the river is made again
 * without them (their lanes freed), until a round leaves nothing more out; planning again
 * moves every lane, so a later round can be worse, and the best round is kept.
 *
 * The end fans need length: nested curves m pad gaps apart reaching across by D need about
 * 2 D / tan( acos( pitch / g ) ) along the spine (g the mean of a pad gap and a lane gap).  A
 * spine that ends nearer its last pads than that gets its fan moved into the river (the lanes
 * of the fan nets start there, side events keep off it) and a problem ("fan room") says so.
 */
class BRAID_RIVER_BUILD
{
public:
    struct PAD
    {
        int      m_id = -1;
        int      m_net = -1;
        VECTOR2I m_pos;
        VECTOR2I m_size;              ///< Full size along its own axes.
        double   m_orient = 0.0;      ///< Radians.
        bool     m_eitherLayer = false;
        VECTOR2D m_outward;           ///< The way a trace leaves it (unit), zero: any.
        bool     m_atStart = false;   ///< A pad of the start footprint.
        bool     m_atEnd = false;
        std::string m_name;
    };

    struct PARAMS
    {
        int    m_trackWidth = 200000;
        int    m_clearance = 150000;
        int    m_viaDiameter = 600000;
        int    m_viaDrill = 300000;
        int    m_cornerRadius = 0;    ///< 0: half the width plus a pitch.
        double m_lead = 0.6;
        double m_reach = 25e6;
        double m_localLength = 6e6;
        double m_crossLength = 10e6;  ///< A net from one side to the other with its pads nearer
                                      ///< than this along the river crosses under it.
        double m_eventGap = 0.0;      ///< 0: one and a half track pitches.
        double m_reuseGap = 0.0;      ///< 0: two via pitches.
        double m_endRoom = 2e6;       ///< No side event nearer the ends than this.
        int    m_extraLanes = 0;
        bool   m_freeStartOrder = true;
        double m_step = 250000;       ///< Lane sampling along the spine (IU).
        bool   m_arcs = true;
        double m_peelHandle = 0.45;   ///< The curves' handles, of the distance they span.
        int    m_holeToHole = 250000; ///< The least gap between two of the river's holes.
        int    m_margin = 5000;       ///< Over the clearance in every check (arcs bow off chords).
        int    m_rounds = 12;         ///< Rounds of leaving nets out and planning again, at most.
        bool   m_fanRoom = true;      ///< Move a short end fan into the river (else report it).
        std::set<int> m_exclude;      ///< Nets kept out of the river from the start.
        std::map<int, int> m_netWidth;   ///< Nets drawn wider than m_trackWidth (power); the
                                         ///< lanes are a pitch apart for the widest.
        bool   m_drawDirty = false;   ///< Diagnosis only: draw what is not clean (and say so).
        bool   m_laneProbe = true;    ///< Probe the lane positions and plan around what blocks.
        bool   m_detours = true;      ///< Curves outside the river may bend aside (two cubics).
        int    m_orders = 3;          ///< Event orders tried each round (1 to 3), the best kept.

        /**
         * Banks only (trunk rivers): the spine runs alongside the pin rows it serves, every pad a
         * bank terminal standing where it is (no lead, no fans, no crossings: a net from bank
         * to bank rides a lane like any other).  A pad's foot is straight across to its lane, on
         * the front when no occupied lane is in the way, else a straight strip on the back with
         * a via in the lane (through-hole pads take it themselves); a foot the board blocks gets
         * a via beside its pad.  Lanes are not planned round what blocks them (the room is only
         * reported), curves do not bend aside.  The model's four rules and nothing more.
         */
        bool   m_bank = false;
        int    m_maxExtraLanes = 6;   ///< With lanes blocked, widths up to this many over the least.

        /**
         * Would a track of the river's width along aSeg on aLayer (0 front, 1 back) of net aNet
         * collide with something on the board?  aWhat gets what, in words.  Optional: without
         * it the board is not seen.
         */
        std::function<bool( const SEG& aSeg, int aLayer, int aNet, std::string* aWhat )>
                m_trackBlocked;

        /// The same for a through via of aNet at aPos.
        std::function<bool( const VECTOR2I& aPos, int aNet, std::string* aWhat )> m_viaBlocked;

        /// A net's name for the reasons in words (else "net N").
        std::function<std::string( int aNet )> m_netName;
    };

    enum class PIECE_KIND
    {
        TRACK,
        VIA
    };

    struct PIECE
    {
        PIECE_KIND       m_kind = PIECE_KIND::TRACK;
        int              m_layer = 0;     ///< 0 front, 1 back.
        SHAPE_LINE_CHAIN m_line;
        std::vector<VECTOR2I> m_chords;   ///< The track's points before the arcs (checked).
        VECTOR2I         m_pos;
        std::string      m_what;          ///< lane, peel, tap, fan, dive.
    };

    struct NET_RESULT
    {
        int                m_net = -1;
        std::string        m_status;      ///< river, crossing, local, unreached, dropped,
                                          ///< left out.
        std::string        m_why;         ///< Left out: why (also a tap left out).
        std::vector<PIECE> m_pieces;
    };

    struct PROBLEM
    {
        std::string m_kind;
        int         m_net = -1;
        VECTOR2I    m_at;
        std::string m_words;
    };

    BRAID_RIVER_BUILD( const std::vector<VECTOR2I>& aSpine, const std::vector<PAD>& aPads,
                       const PARAMS& aParams );
    ~BRAID_RIVER_BUILD();

    bool IsValid() const { return m_valid; }

    const BRAID_RIVER*             Plan() const { return m_plan.get(); }
    const std::vector<NET_RESULT>& Nets() const { return m_nets; }
    const std::vector<PROBLEM>&    Problems() const { return m_problems; }

    double Length() const { return m_length; }
    int    Pitch() const { return m_pitch; }
    int    CornerRadius() const { return m_radius; }

    /// The rounded spine as chords.
    const std::vector<VECTOR2D>& Spine() const { return m_pts; }

    /// Width of the copper band at aS (outermost lanes in use, plus a pitch), IU; 0 empty.
    double WidthAt( double aS ) const;

    /// Point and unit tangent of the rounded spine at aS.
    VECTOR2D PointAt( double aS ) const;
    VECTOR2D TangentAt( double aS ) const;

    /// Arclength of the spine point nearest aP, and the signed distance (along n).
    double Project( const VECTOR2D& aP, double* aAcross ) const;

    /// A lane's offset from the spine at aS, the bubbles in.
    double Offset( int aLane, double aS ) const;

    int ViaCount() const;

    /**
     * Lanes the board leaves about the spine at aS: the lane positions (half pitches apart)
     * clear of the board each side of the spine, contiguous with it, as lanes a pitch apart;
     * 0 where the spine itself is blocked, -1 when the lanes were not probed.  The blocks are
     * grown by a pitch along the spine; here they are taken at their own length.
     */
    int RoomAt( double aS ) const;

    /// Rounds the river was made in (leaving nets out between them).
    int Rounds() const { return m_rounds; }

    /// The round kept (the best: most nets drawn, then fewest vias).
    int BestRound() const { return m_bestRound; }

    /// One pin swap: the nets of two pads exchanged, and the plan's vias before and after.
    struct SWAP
    {
        int m_padA = -1;      ///< PAD::m_id.
        int m_padB = -1;
        int m_netA = -1;      ///< The nets on them before the swap.
        int m_netB = -1;
        int m_before = 0;
        int m_after = 0;
    };

    /**
     * Pin-swap advice: which exchanges of nets between two pads of one group (aGroups: pad
     * ids that may swap among themselves, a connector's pads, a part's equivalent pins) take
     * the most vias out of the plan.  Each is planned again in full (BRAID_RIVER, the pads'
     * contacts where they are), not guessed.  aSequence false: the best single swaps from this
     * plan, ranked, aMax at most.  True: a sequence, each the best after the ones before it (a
     * pad swaps once), while the vias drop, aMax at most.  Copper is not built: the numbers
     * are the plan's (dives and fan vias); build again with the swaps made to see the board.
     */
    std::vector<SWAP> SwapAdvice( const std::vector<std::vector<int>>& aGroups, bool aSequence,
                                  int aMax ) const;

    /// Where the start and end fans meet the lanes (0 and Length() unless moved in).
    double FanS0() const { return m_fanS0; }
    double FanS1() const { return m_fanS1; }

private:
    struct BUBBLE
    {
        double m_s;
        int    m_lane;
    };

    double rawOffset( int aLane, double aS ) const;
    void   tabulate();
    void   roundSpine( const std::vector<VECTOR2I>& aSpine, int aRadius );
    VECTOR2D lanePoint( int aLane, double aS ) const;
    void   build( const std::vector<PAD>& aPads );

    bool                         m_valid = false;
    PARAMS                       m_params;
    int                          m_pitch = 0;
    int                          m_widest = 0;
    std::vector<std::pair<double, int>> m_room;   ///< Lanes the board leaves, along the spine.
    int                          m_radius = 0;
    double                       m_bubble = 0.0;
    double                       m_bubbleFlat = 0.0;
    double                       m_bubbleRamp = 0.0;
    std::vector<VECTOR2D>        m_pts;       ///< The rounded spine, dense.
    std::vector<double>          m_arc;
    std::vector<VECTOR2D>        m_tan;
    double                       m_length = 0.0;
    std::unique_ptr<BRAID_RIVER> m_plan;
    std::vector<BUBBLE>          m_bubbles;
    std::vector<std::vector<double>> m_table;   ///< Offsets per TABLE_STEP, per lane.
    std::vector<NET_RESULT>      m_nets;
    std::vector<PROBLEM>         m_problems;
    std::map<int, std::string>   m_leftOut;   ///< Nets out of the plan, why.
    struct LANE_BLOCK
    {
        int    m_slot;      ///< Half pitches from the spine.
        double m_s0;
        double m_s1;
    };

    std::vector<LANE_BLOCK>      m_laneBlocks;   ///< Lane positions the checks found blocked.
    std::set<int>                m_laneFailed;   ///< Nets whose lane was blocked this build.
    std::vector<BRAID_RIVER::NET> m_planInput;   ///< What the plan was made from.
    std::map<long long, std::pair<int, std::shared_ptr<std::vector<std::vector<std::pair<double, double>>>>>>
                                 m_slotCache;   ///< Blocked lane positions per rounded spine.
    BRAID_RIVER::PARAMS          m_planParams;
    std::map<int, std::string>   m_failed;    ///< Nets this build could not draw clean, why.
    int                          m_rounds = 0;
    int                          m_bestRound = 0;
    int                          m_order = 0;
    double                       m_fanS0 = 0.0;
    double                       m_fanS1 = 0.0;
};

} // namespace PNS

#endif // __PNS_BRAID_RIVER_H
