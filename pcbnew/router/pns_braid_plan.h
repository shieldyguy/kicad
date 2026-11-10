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

#ifndef __PNS_BRAID_PLAN_H
#define __PNS_BRAID_PLAN_H

#include <map>
#include <optional>
#include <set>
#include <vector>

#include "pns_braid_exits.h"

namespace PNS {

/**
 * Topology of a two-layer braid: which nets stay on F.Cu, which dive to B.Cu in which
 * groups, in what order the groups go, and the lane order of the bundle before and after
 * each stage.  A port of the topology half of braid-router's layeredPlan (src/model.ts);
 * the geometry half (stage windows along the spine, underpasses, exits, the smooth lane
 * interpolation) belongs to BRAID_SPINE.
 *
 * Pure: nets are plain ints, nothing here touches a board, so it runs headless.
 *
 *   F.Cu keeps the largest set of nets already in the right relative order (a longest
 *        increasing subsequence of the pin permutation).  They never dive.
 *   B.Cu takes everyone else in groups, each in order among itself.  At each stage one
 *        group dives, slides under the bundle to where it belongs, and surfaces.
 *
 * Results match the prototype exactly, tie-breaks included.
 */
class BRAID_PLAN
{
public:
    /**
     * @param aStartOrder nets in start-lane order (the prototype's START_ORDER).
     * @param aTargetOrder the same nets in the order they must leave the bundle.
     * @param aDue per net, how soon it leaves the bundle (the prototype's early[n].s).  It
     *             only orders the stages: groups whose earliest net is due soonest go first.
     *             A net with no entry counts as due last.
     * @param aGroups hand-made B.Cu groups.  Used when ValidGroups() passes, otherwise the
     *                plan falls back to the automatic first-fit groups.
     * @param aPairs differential pairs (P, N): a pair is one unit, diving, surfacing and
     *               keeping its lanes together.  A pair neighbouring in both orders, in the same
     *               order, plans as one net (the automatic groups made on the orders with each
     *               pair one net); a hand-made group holding one of a pair takes the other too.
     *               A pair apart, or crossing itself, plans as two nets (PairsKept() says so).
     */
    BRAID_PLAN( const std::vector<int>& aStartOrder, const std::vector<int>& aTargetOrder,
                const std::map<int, double>& aDue,
                const std::optional<std::vector<std::vector<int>>>& aGroups = std::nullopt,
                const std::vector<std::pair<int, int>>& aPairs = {} );

    /// The pairs planned as one unit: in no group apart, never one diving without the other.
    const std::vector<std::pair<int, int>>& PairsKept() const { return m_pairsKept; }

    /**
     * aGroups with every pair of aPairs whole: a group holding one net of a pair takes the
     * other (out of any other group).
     */
    static std::vector<std::vector<int>> WholePairs( const std::vector<std::vector<int>>& aGroups,
                                                     const std::vector<std::pair<int, int>>& aPairs );

    /// False if start and target are not the same set of distinct nets; the plan is then empty.
    bool IsValid() const { return m_valid; }

    const std::vector<int>& StartOrder() const { return m_start; }
    const std::vector<int>& TargetOrder() const { return m_target; }

    /// Position of a net in the target order, or -1.
    int Rank( int aNet ) const;

    /// Nets that stay on F.Cu, in start-lane order.
    const std::vector<int>& Kept() const { return m_kept; }

    /// B.Cu groups, each sorted by start lane, in group (not stage) order.
    const std::vector<std::vector<int>>& Groups() const { return m_groups; }

    /// True when the hand-made groups passed ValidGroups() and were used.
    bool UsesHandMadeGroups() const { return m_handMade; }

    /// Group indices in stage order: by due (earliest net of the group), then group index.
    const std::vector<int>& StageOrder() const { return m_stageOrder; }

    int StageCount() const { return (int) m_stageOrder.size(); }

    /// Nets that dive at stage k, sorted by start lane.
    const std::vector<int>& StageNets( int aStage ) const;

    /// Lane orders: Orders()[k] before stage k, Orders()[k + 1] after it; StageCount() + 1 rows.
    const std::vector<std::vector<int>>& Orders() const { return m_orders; }

    /**
     * Lane of a net between stages: before stage aStage (0 = at the start, StageCount() = after
     * the last stage).  The index part of the prototype's laneAt; the interpolation inside a
     * stage window is geometry.  -1 for an unknown net or stage.
     */
    int LaneAt( int aNet, int aStage ) const;

    /// Does this net dive to B.Cu at some stage?
    bool Dives( int aNet ) const;

    /**
     * Vias the stages cost: two per diving net, one for a net in the last stage that lands
     * on a pad taking a trace on either layer (through-hole), so it stays on B.Cu to the pad.
     *
     * The prototype also requires that no underpass comes after the last stage for that
     * one-via case, and merges a net's stage with nearby underpasses (saving two vias each).
     * Underpasses are geometry, so the caller adds those; with no underpasses this matches the
     * prototype's via count.
     */
    int ViaCount( const std::set<int>& aLandsOnEitherLayer = {} ) const;

    /// Pairs of nets whose order flips between start and target: crossings, however routed.
    int InversionCount() const;

    /**
     * Is a hand-made partition usable: no empty group, no net twice, every net a start net,
     * and every group and the remaining F.Cu set in target order when read in start-lane
     * order?
     */
    static bool ValidGroups( const std::vector<std::vector<int>>& aGroups,
                             const std::vector<int>& aStartOrder,
                             const std::vector<int>& aTargetOrder );

    /**
     * Indices of a longest strictly increasing subsequence of aSeq, ascending.  Ties go to
     * the earliest predecessor and the earliest end, as the prototype's lisIndices.
     */
    static std::vector<int> LisIndices( const std::vector<int>& aSeq );

    /// How a regrouping moves its net (see Regroupings()).
    enum class REGROUP_KIND
    {
        CURRENT,   ///< Nothing moves: the plan as it is.
        SURFACE,   ///< A diving net stays on the front layer instead.
        ALONE,     ///< The net dives in a new group of its own (the last stage, with equal dues).
        JOIN       ///< The net dives with another existing group.
    };

    static const char* RegroupName( REGROUP_KIND aKind );

    /// A partition next to this plan's, for one net: what dragging that net's via may snap to.
    struct REGROUP
    {
        REGROUP_KIND                  m_kind = REGROUP_KIND::CURRENT;
        int                           m_group = -1;    ///< JOIN: the joined group, an index into
                                                       ///< this plan's Groups(); else -1.
        std::vector<std::vector<int>> m_groups;        ///< The whole partition, each group in
                                                       ///< start-lane order, none empty.
        int                           m_viaCount = 0;  ///< ViaCount() of the plan it gives.
        int                           m_stageCount = 0;
    };

    /**
     * The legal partitions one move of aNet away from this plan, as hand-made groups: a diving
     * net may surface (stay on the front layer), dive alone, or join another group; a front
     * layer net may dive alone or join a group.  Every one passes ValidGroups(); the current
     * partition comes first (kind CURRENT), then SURFACE, ALONE and JOIN by group index, a
     * partition already listed not again.  Costs are the plan's, with aLandsOnEitherLayer as
     * for ViaCount().  Empty for a net not in the plan or an invalid plan.
     */
    std::vector<REGROUP> Regroupings( int aNet,
                                      const std::set<int>& aLandsOnEitherLayer = {} ) const;

    // ---- Exits (peel-offs) ----
    //
    // Build the plan from a BRAID_EXITS: start order its StartOrder(), target its
    // TargetOrder(), due its Due().  Then give each stage a window along the spine
    // (LayoutStages(), or the caller's own) and Schedule(): the plan learns each net's
    // runway, places the exits, and splits the spine into stretches where the set and order
    // of nets is fixed or moving through one stage.  With every net an END exit nothing
    // above changes: the stretches are the stage windows and the gaps between them.

    using STAGE_WINDOW = BRAID_EXITS::WINDOW;

    /// How LayoutStages() spaces stages along the spine; the defaults are the prototype's px.
    struct STAGE_LAYOUT
    {
        double m_start = 34.0;        ///< The first stage starts here (lo * L + 4).
        double m_endReserve = 20.0;   ///< Stages end this far before the end, squeezed to fit.
        double m_gap = 14.0;          ///< Between stages.
        double m_minLength = 40.0;    ///< A stage is max( m_minLength, m_perShift * shift
        double m_perShift = 13.0;     ///< + m_base ) long, shift the most lanes any net
        double m_base = 18.0;         ///< moves in it.
        double m_minSqueezed = 28.0;  ///< Squeezing stops when the longest is this long.

        /// The prototype's lengths scaled from its 11 px pitch to aPitch.
        static STAGE_LAYOUT ForPitch( double aPitch );
    };

    /**
     * Stage windows packed from the start of a spine of length aLength, in stage order, as
     * the prototype's layeredPlan places them before it steps around no-via zones, locked
     * copper and underpasses (those are the board's, so the geometry adds them).  aNudges[k]
     * (missing: 0) moves stage k later, never earlier.
     */
    std::vector<STAGE_WINDOW> LayoutStages( double aLength, const STAGE_LAYOUT& aLayout,
                                            const std::vector<double>& aNudges = {} ) const;

    /// With the prototype's STAGE_LAYOUT and no nudges.
    std::vector<STAGE_WINDOW> LayoutStages( double aLength ) const;

    /**
     * Fit the exits to the stages.  Each net's need is aExits.Params().m_exitMargin past the
     * end of the last stage that moves it (it dives, or its lane changes); the exits are
     * placed with it (BRAID_EXITS::Place(), which pushes an exit later when the params allow).
     * False, and nothing scheduled, when the plan is invalid, aWindows is not one per stage
     * or aExits is not over this plan's start order.
     */
    bool Schedule( const BRAID_EXITS& aExits, const std::vector<STAGE_WINDOW>& aWindows );

    bool Scheduled() const { return m_scheduled; }

    const std::vector<STAGE_WINDOW>& Windows() const { return m_windows; }

    /// Arclength each net must stay in the bundle to (0 for a net no stage moves).
    double Need( int aNet ) const;
    const std::map<int, double>& Needs() const { return m_need; }

    /// The placed exits, by net number, and one net's.
    const std::vector<BRAID_EXITS::EXIT>& Exits() const { return m_exits; }
    const BRAID_EXITS::EXIT* ExitOf( int aNet ) const;

    /**
     * What the schedule cannot satisfy: LATE nets (with m_by, the arclength short of their
     * need), PAST_END (the last stage ends within m_exitMargin of the end), CROWDED and
     * INSIDE exits.
     */
    const std::vector<BRAID_EXITS::PROBLEM>& Problems() const { return m_problems; }

    /// The prototype's late count: LATE side exits, plus one when a stage runs past the end.
    int LateCount() const;

    /// The bundle along the spine: consecutive stretches covering [ 0, length ].
    const std::vector<BRAID_EXITS::STRETCH>& Stretches() const { return m_stretches; }

    /// The stretch holding arclength aS, or nullptr.
    const BRAID_EXITS::STRETCH* StretchAt( double aS ) const;

    /**
     * Nets in the bundle at arclength aS in lane order (inside a stage window, the order it
     * moves from); empty when not scheduled.
     */
    std::vector<int> NetsAt( double aS ) const;

    /// A net's lane among NetsAt( aS ), or -1 when it is not in the bundle there.
    int LaneAtArc( int aNet, double aS ) const;

private:
    bool inOrder( const std::vector<int>& aNets ) const;
    std::vector<std::vector<int>> autoGroups() const;
    int startLane( int aNet ) const;

    bool                          m_valid;
    bool                          m_handMade;
    std::vector<int>              m_start;
    std::vector<int>              m_target;
    std::map<int, double>         m_due;
    std::map<int, int>            m_startLane;
    std::map<int, int>            m_rank;
    std::vector<int>              m_kept;
    std::vector<std::vector<int>> m_groups;
    std::vector<int>              m_stageOrder;
    std::vector<std::vector<int>> m_orders;
    std::vector<std::pair<int, int>> m_pairsKept;

    bool                              m_scheduled = false;
    double                            m_length = 0.0;
    std::vector<STAGE_WINDOW>         m_windows;
    std::map<int, double>             m_need;
    std::vector<BRAID_EXITS::EXIT>    m_exits;
    std::vector<BRAID_EXITS::PROBLEM> m_problems;
    std::vector<BRAID_EXITS::STRETCH> m_stretches;
};

} // namespace PNS

#endif // __PNS_BRAID_PLAN_H
