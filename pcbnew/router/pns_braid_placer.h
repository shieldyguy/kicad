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

#ifndef __PNS_BRAID_PLACER_H
#define __PNS_BRAID_PLACER_H

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>

#include <wx/string.h>

#include <eda_units.h>

#include <math/vector2d.h>

#include "pns_braid_bundle.h"

#include "pns_line.h"
#include "pns_node.h"
#include "pns_placement_algo.h"
#include "pns_sizes_settings.h"
#include "pns_via.h"

namespace PNS {

class ROUTER;

/**
 * Braid router placement algorithm.
 *
 * Clicks lay down the vertices of a spine polyline and the head follows the cursor.
 *
 * With two or more bundle pads (SetBundlePads(), the pads selected when the tool was entered)
 * the spine carries a static two-layer bundle (milestone 3): each pad's net runs from that pad
 * to the net's other pad nearest the spine's end, built by BRAID_BUNDLE.  The preview shows the
 * whole bundle while the spine is edited; finishing commits every track and via, both layers,
 * in one undo step.
 *
 * Milestone 4 (first half): the bundle reads the live board.  Each rebuild hands BRAID_BUNDLE
 * two probes into the world node, a lane-width track and a via, with the rule resolver's
 * clearances; a probe of a bundle net lets that net's own copper through.  After each rebuild
 * every bundle piece is put into a scratch branch and checked against everything else there
 * (Collisions()): the honest DRC readout until fanout exists.
 *
 * Milestone 5 (first part): editing.  With a bundle, finishing the drawing (FixRoute with
 * aForceFinish: a double-click or End) does not commit; it drops the head and enters editing
 * (BeginEditing()).  While editing, the spine's own vertices can be moved, inserted and
 * removed, and each stage nudged along the spine; every edit rebuilds the bundle.
 * CommitPlacement() (or FixRoute with aForceFinish again) commits it all in one undo step;
 * AbortPlacement() commits nothing.  Move() changes nothing while editing.
 *
 * Milestone 5 (second part): regrouping by dragging, the declarative way.  A grabbed net
 * (BeginRegroup()) has a few legal regroupings one move away (BRAID_PLAN::Regroupings()): its
 * group's partner states.  Each is built once, as a whole bundle with obstacles, nudges and its
 * collision count, when the drag starts; the drag then only picks among them by the target the
 * cursor is over (DragRegroupTo(): another stage joins it, open bundle dives it alone, off the
 * bundle keeps it on the front layer), so a frame costs no rebuild.  A chosen regrouping
 * becomes hand-made groups, kept through later edits; when the spine as edited gives a net
 * order they do not fit, the plan falls back to automatic groups (the status says so) and the
 * hand-made ones come back once they fit again.  Stage nudges are remapped across a regroup: a
 * stage keeps its nudge when its group, but for the grabbed net, is a group that was there
 * before; a new group starts unnudged and a group that went takes its nudge with it.
 *
 * Edits made while editing are kept as history: UndoEdit() and RedoEdit() step through them.
 * An edit made on its own (a vertex removed, a stage nudged) is one step; edits between
 * BeginEditStep() and EndEditStep() (a drag, every frame of it) are one step together, and
 * CancelEditStep() puts back what was there when the step began.  Each step keeps the bundle
 * it showed, so stepping back shows the very same bundle again and costs no rebuild.
 *
 * Every rebuild probes the world through a cache that lives as long as the placement: the
 * world does not change while a bundle is drawn or edited, so an answer once given holds.
 * The cache is dropped when anything a probe depends on changes (sizes, nets, own pads).
 *
 * Layers (any copper count): a bundle runs on two copper layers, its front layer and its other
 * layer (BundleLayers()).  The front layer is one every start pad is on: the active layer when
 * they all reach it (through-hole pads), else the first they share (SMD pads on F.Cu force
 * F.Cu).  The other layer is the one KiCad's routing layer pair pairs with the front layer;
 * without one, B.Cu (F.Cu when the front is B.Cu).  SetOtherLayer() and CycleOtherLayer() choose
 * another, live, one edit step while editing.  Vias span exactly the pair: through vias when
 * the pair is the two outer layers or the board's rules forbid blind and buried vias, else
 * blind or buried vias.  An end pad on the other layer only is reached by the fan through a via
 * near it (milestone 8); an end pad on neither layer is a named problem and the bundle is
 * refused.
 *
 * Milestone 8: fanout.  The bundle joins every pad to its lane's end by a fan piece checked
 * against the board (probes that see the bundle's other pads too) and, where the construction
 * collides, walked around with PNS walkaround (on a branch holding the bundle's own copper).  A
 * net whose fan cannot be made clean is left out at that end and named in the status; the
 * bundle may still be accepted, that net left as ratsnest.  Collisions now cover everything the
 * bundle draws, fans included, and accepting is refused while anything drawn collides.  A fan is
 * taken from the bundle before when its end is unchanged (a mid-spine edit), not built again.
 *
 * Without bundle pads it is the milestone 1 spike: finishing commits the spine as one
 * straight-segment track on the start item's net.  No walkaround, no shove; DRC is the
 * board's business.  See braid-router's docs/kicad-native-plan.md.
 */
class BRAID_PLACER : public PLACEMENT_ALGO
{
public:
    BRAID_PLACER( ROUTER* aRouter );
    ~BRAID_PLACER() override;

    bool Start( const VECTOR2I& aP, ITEM* aStartItem ) override;
    bool Move( const VECTOR2I& aP, ITEM* aEndItem ) override;
    bool FixRoute( const VECTOR2I& aP, ITEM* aEndItem, bool aForceFinish = false ) override;
    std::optional<VECTOR2I> UnfixRoute() override;
    bool CommitPlacement() override;
    bool AbortPlacement() override;
    bool HasPlacedAnything() const override;

    bool SetLayer( int aLayer ) override;
    void UpdateSizes( const SIZES_SETTINGS& aSizes ) override;

    const ITEM_SET Traces() override;
    const VECTOR2I& CurrentStart() const override { return m_spine.front(); }
    const VECTOR2I& CurrentEnd() const override { return m_head; }
    const std::vector<NET_HANDLE> CurrentNets() const override;
    int CurrentLayer() const override { return m_layer; }
    NODE* CurrentNode( bool aLoopsRemoved = false ) const override;

    void GetModifiedNets( std::vector<NET_HANDLE>& aNets ) const override;

    /// The fixed spine vertices, start first (the head is not included).
    const std::vector<VECTOR2I>& Spine() const { return m_spine; }

    /**
     * The bundle's start pads.  Items that are not pads, have no net, or repeat a net are
     * skipped; none left means no bundle (a single track, as milestone 1).  (Hero finding 10)
     * One pad is a braid of one: a single connection in the same mode, spine, curved ends,
     * detours, layer change, arcs and all.
     */
    void SetBundlePads( const std::vector<ITEM*>& aPads );

    bool IsBundle() const { return !m_bundlePads.empty(); }

    /// The bundle as last previewed or committed; null without bundle pads or a spine.
    const BRAID_BUNDLE* Bundle() const { return m_bundle.get(); }

    /// Where the other layer of a bundle came from.
    enum class OTHER_FROM
    {
        CHOSEN,     ///< SetOtherLayer() / CycleOtherLayer()
        PAIR,       ///< The routing layer pair
        FALLBACK    ///< No pair for the front layer: the outer layer opposite it
    };

    /// The layers a bundle is built on, worked out with every rebuild.
    struct LAYERS
    {
        int                   m_front = 0;      ///< PNS layer every net runs on by default.
        int                   m_other = 0;      ///< PNS layer groups dive to, underpasses run on.
        OTHER_FROM            m_otherFrom = OTHER_FROM::FALLBACK;
        VIATYPE               m_viaType = VIATYPE::THROUGH;
        PNS_LAYER_RANGE       m_viaLayers;      ///< What every bundle via spans.
        bool                  m_blindRefused = false;   ///< Through vias only because the rules
                                                        ///< forbid the blind/buried ones.
        bool                  m_throughOnly = false;    ///< Through vias only, as asked or as
                                                        ///< the board has no other (finding 17).
        std::vector<wxString> m_problems;       ///< Pads neither layer reaches, in words.
        std::vector<wxString> m_otherLayerPads; ///< End pads on the other layer only, reached
                                                ///< through a via by the fan, in words.
        std::vector<wxString> m_ownLayerPads;   ///< End pads on neither layer but one the vias
                                                ///< reach: a via beside each, in words.
    };

    /// The layers of the bundle on show (or, before there is one, as they would be now).
    const LAYERS& BundleLayers() const { return m_bundleLayers; }

    /**
     * Make aLayer (a PNS copper layer) the bundle's other layer and rebuild; one edit step while
     * editing.  False for the front layer, a layer the board does not have, or no change.
     */
    bool SetOtherLayer( int aLayer );

    /// The next (aStep 1) or previous (-1) enabled copper layer but the front as other layer.
    bool CycleOtherLayer( int aStep );

    /// The other layer set by SetOtherLayer(), if any.
    std::optional<int> ChosenOtherLayer() const { return m_otherChosen; }

    /**
     * Forget the other layer chosen: back to the layer pair's (or the fallback) and rebuild;
     * one edit step while editing.  False when none was chosen.
     */
    bool ResetOtherLayer();

    /**
     * The copper gap between neighbouring lanes where no via is near (BRAID_BUNDLE::PARAMS::
     * m_laneGap): 0 is the clearance, less is raised to it (the status says so).  Rebuilds; one
     * edit step while editing.  False for no change.
     */
    bool SetLaneGap( int aGap );

    /// The lane gap asked for (0: the clearance).  The bundle's LaneGap() is the one used.
    int LaneGap() const { return m_laneGap; }

    /// The clearance the bundle keeps (the rules'): the least lane gap there is.  The largest
    /// the rule resolver asks between two bundle nets on the bundle's layers, never less than
    /// the sizes' clearance.
    int Clearance() const { return m_clearance; }

    /// As Clearance(), between a bundle via and another bundle net's track or via.
    int ViaClearance() const { return m_viaClearance; }

    /**
     * The width aNet's tracks are drawn at: TrackWidth() when a width is asked for or every
     * bundle net's class gives the same, else the net's own class's.  TrackWidth() is then the
     * widest of them, which the lanes are spaced for (MixedWidths()).
     */
    int NetTrackWidth( NET_HANDLE aNet ) const;

    bool MixedWidths() const { return m_widthAsked == 0 && !m_netWidths.empty(); }

    /**
     * The width of every bundle track (IU).  0 (the default) is the width the sizes give (the
     * net class's, as UpdateSizes() hands it); less than the rules allow (MinTrackWidth()) is
     * raised to that, and the status says so.  Rebuilds; one edit step while editing.  False
     * for no change.
     */
    bool SetTrackWidth( int aWidth );

    /// The track width asked for (0: the sizes').  TrackWidth() is the one used.
    int TrackWidthAsked() const { return m_widthAsked; }

    /// The track width in use: as asked, raised to the rules' minimum, or the sizes'.
    int TrackWidth() const { return m_width; }

    /// The track width the sizes give (the net class's): what 0 asks for.
    int SizesTrackWidth() const { return m_sizesWidth; }

    /// The narrowest track the rules allow for every bundle net (board minimum, custom rules).
    int MinTrackWidth() const { return m_minWidth; }

    /**
     * The bundle's via diameter and drill (IU), each 0 (the default) for the sizes' (the
     * rules').  Each is raised to the rules' minimum, and the diameter to the drill plus the
     * board's least annular ring both sides; the status says so.  Rebuilds; one edit step while
     * editing.  False for no change.  The via pitch the lanes spread to follows the diameter.
     */
    bool SetViaDiameter( int aDiameter );
    bool SetViaDrill( int aDrill );

    int ViaDiameterAsked() const { return m_viaDiameterAsked; }
    int ViaDrillAsked() const { return m_viaDrillAsked; }

    /// The via diameter and drill in use.
    int ViaDiameter() const { return m_viaDiameter; }
    int ViaDrill() const { return m_viaDrill; }

    /// What 0 asks for: the sizes' via.
    int SizesViaDiameter() const { return m_sizesViaDiameter; }
    int SizesViaDrill() const { return m_sizesViaDrill; }

    /// The smallest via the rules allow for every bundle net.
    int MinViaDiameter() const { return m_minViaDiameter; }
    int MinViaDrill() const { return m_minViaDrill; }

    /// The steepest and gentlest ramp slope SetRampSlope() takes; beyond is clamped.
    static constexpr double MIN_RAMP_SLOPE = 0.05;
    static constexpr double MAX_RAMP_SLOPE = 1.0;

    /**
     * How sharply the lanes spread at vias and close again: the steepest the outermost lane
     * runs (BRAID_BUNDLE::PARAMS::m_rampSlope, rise over run; 1, the default, is 45 degrees).
     * Clamped to MIN_RAMP_SLOPE .. MAX_RAMP_SLOPE (the status says so).  The spacing may still
     * ask for a gentler ramp.  Rebuilds; one edit step while editing.  False for no change.
     */
    bool SetRampSlope( double aSlope );

    /// The ramp slope in use (clamped).
    double RampSlope() const { return m_rampSlope; }

    /// A PNS layer's name, "F.Cu", "In2.Cu".
    wxString LayerName( int aLayer ) const;

    /// The pair in words: "F.Cu + In2.Cu, through vias", "F.Cu + In2.Cu, blind vias F.Cu-In2.Cu".
    wxString LayerPairText() const;

    /// The nets of Bundle(), by its net index.
    const std::vector<NET_HANDLE>& BundleNets() const { return m_bundleNets; }

    /// Differential pairs among the bundle's nets (P, N), bundle net indices, and their gap
    /// from the rules (IU, 0 when none is set).
    const std::vector<std::pair<int, int>>& Pairs() const { return m_pairs; }
    int PairGap() const { return m_pairGap; }

    /// Each pair: kept together or not, and its skew (length difference), in words.
    wxString PairText() const;

    /**
     * Stop drawing and edit the bundle: the head is dropped, the fixed spine stays.  Needs a
     * bundle and at least two spine vertices.  Nothing is committed.
     */
    bool BeginEditing();

    /**
     * What a person shaped on the spine, beyond the panel's values (BRAID_SETTINGS holds those):
     * the spine and everything placed along it.  An accepted braid keeps it (PCB_BRAID), with
     * the detours of its bundle as hints, so a bundle built again from it is the same bundle.
     */
    struct EDITS
    {
        std::vector<VECTOR2I>                               m_spine;
        std::vector<double>                                 m_nudges;
        std::optional<std::vector<std::vector<NET_HANDLE>>> m_groups;
        std::optional<int>                                  m_other;   ///< PNS layer, chosen.
        std::map<NET_HANDLE, double>                        m_peelNudges;
        std::set<NET_HANDLE>                                m_peelToEnd;
        std::optional<double>                               m_layerChange;
        std::vector<BRAID_BUNDLE::PARAMS::DETOUR_HINT>      m_detourHints;
    };

    /// The edits as they are now (after a commit too: the placer keeps them until it starts
    /// again).
    EDITS Edits() const;

    /**
     * Edit at once from aEdits, without drawing: just after Start() and SetBundlePads() (the
     * panel's values handed already), the spine and everything on it as aEdits has them, one
     * rebuild.  The edit history starts here.  False when that gives no bundle.
     */
    bool BeginEditingWith( const EDITS& aEdits );

    /// The bundle's start pads as SetBundlePads() kept them, in order (one per net).
    std::vector<ITEM*> BundlePadItems() const;

    /// Back to drawing from the last spine vertex; stage nudges are kept.
    void EndEditing();

    bool IsEditing() const { return !m_idle && m_editing; }

    /**
     * Edits while editing; each rebuilds the bundle and returns false when it did nothing
     * (not editing, no such vertex or stage, or the edit would leave fewer than two vertices).
     */
    bool MoveSpineVertex( int aIndex, const VECTOR2I& aPos );

    /// Replace the whole spine (at least two vertices) in one edit: one rebuild.
    bool SetSpine( const std::vector<VECTOR2I>& aSpine );

    /**
     * Where InsertSpineVertex() would put a vertex for aP: aP's foot on the drawn spine
     * segment nearest it (aSegment, its index).  False when aP is not within aReach of the
     * bundle's rounded spine or the drawn spine.
     */
    bool SpineFootAt( const VECTOR2I& aP, int aReach, int& aSegment, VECTOR2I& aFoot ) const;

    /**
     * Insert a spine vertex on the bundle near aP: on the drawn spine segment nearest aP, at
     * aP's foot on it (SpineFootAt()).  Returns the new vertex's index, the index of a vertex
     * already there, or -1.
     */
    int InsertSpineVertex( const VECTOR2I& aP, int aReach );

    bool RemoveSpineVertex( int aIndex );

    /**
     * Ask stage aStage's window to sit aOffset (IU) along the spine from where the layout puts
     * it unnudged; it lands on the nearest legal spot (BRAID_BUNDLE::Windows()).  Zero takes
     * the nudge back.
     */
    bool NudgeStage( int aStage, double aOffset );

    /// The nudges asked for, per stage (may be shorter than the stage count).
    const std::vector<double>& StageNudges() const { return m_stageNudges; }

    /**
     * Open a history step (a drag begins): the edits until EndEditStep() make one step.
     * False when not editing or a step is open already.
     */
    bool BeginEditStep();

    /// Close the step: one history step when anything changed.  True when one was made.
    bool EndEditStep();

    /// Put back what was there when the step began (a regroup in hand is dropped) and close it.
    void CancelEditStep();

    bool IsEditStepOpen() const { return m_stepOpen; }

    /**
     * Step back through the edits made since editing began, or forward again.  False with
     * nothing to step to, a step open or a regroup in hand.  A new edit after stepping back
     * drops the steps that could have been redone.
     */
    bool UndoEdit();
    bool RedoEdit();

    int UndoSteps() const { return (int) m_undo.size(); }
    int RedoSteps() const { return (int) m_redo.size(); }

    /// Cache probe answers (the default).  Off, every probe asks the world: for timing.
    void SetProbeCaching( bool aEnable ) { m_probeCaching = aEnable; m_probeCache.clear(); }

    /**
     * The short cuts that change no answer (the default): probes and the collision count pass
     * over what lies too far off for any clearance, and fans are taken from the bundle before
     * (BRAID_BUNDLE::PARAMS::m_previous).  Off, every candidate is asked and every fan built:
     * for comparisons.  Takes effect at the next rebuild.
     */
    void SetShortCuts( bool aEnable ) { m_shortCuts = aEnable; m_probeCache.clear(); }

    /**
     * Build bundles at one pitch throughout (BRAID_BUNDLE::PARAMS::m_uniformPitch), as before
     * the pitch followed the vias.  Off by default.  Rebuilds; one edit step while editing.
     * False for no change.
     */
    bool SetUniformPitch( bool aUniform );

    bool UniformPitch() const { return m_uniformPitch; }

    /**
     * (hero finding 7) Accept commits only the nets that connect at both ends: a net left out
     * (a fan or a peel that did not reach its pad) stays ratsnest, with no dead-end copper.  On,
     * the nets left out are committed too, their copper stopping where it stops (as before).
     * Off by default; it changes nothing in the bundle, only what accept commits.
     */
    void SetCommitLeftOut( bool aCommit ) { m_commitLeftOut = aCommit; }

    bool CommitLeftOut() const { return m_commitLeftOut; }

    /// Does aRun reach its pads at both ends (and, leaving along the way, its peel's pad)?
    bool RunConnects( const BRAID_BUNDLE::RUN& aRun ) const;

    /// The bundle's nets accept would leave out (not connecting), in bundle order; none when
    /// SetCommitLeftOut() is on.
    std::vector<NET_HANDLE> UncommittedNets() const;

    /**
     * (trial finding 17) Vias through the whole board only, never blind or buried, whatever the
     * layer pair.  Unset (the default) follows the board: through vias only when it has no
     * blind or buried via anywhere, and the layers' status says so.  Rebuilds; one edit step
     * while editing.  False for no change.
     */
    bool SetThroughViasOnly( std::optional<bool> aOnly );

    std::optional<bool> ThroughViasOnlyAsked() const { return m_throughOnlyAsked; }

    /// Through vias only, as asked or as the board has it.
    bool ThroughViasOnly() const
    {
        return m_throughOnlyAsked ? *m_throughOnlyAsked : !m_boardHasBlind;
    }

    /**
     * The fans' shape (BRAID_BUNDLE::PARAMS::m_fan): curved by default.  Rebuilds; one edit
     * step while editing.
     */
    void SetFanParams( const BRAID_FAN_PARAMS& aParams );
    const BRAID_FAN_PARAMS& FanParams() const { return m_fanParams; }

    /**
     * The fan numbers a person plays with, each a part of FanParams().  Each rebuilds and is one
     * edit step while editing; false for no change.  Out of range is clamped.
     *
     * SetFanStyle(): curved (the default) or the 45 degree staircase.
     * SetFanMinRadius(): the tightest bend of a curved fan track (IU); 0 or less is the body's
     *     own (one track pitch).
     * SetFanStagger(): how much later a net shifting less starts to spread (BRAID_FAN_PARAMS::
     *     m_deltaStagger), 0 (all together) to MAX_FAN_STAGGER.
     * SetFanHandle(): the curves' handles as a fraction of their ends' distance (BRAID_FAN_
     *     PARAMS::m_handle), MIN_FAN_HANDLE (tight) to MAX_FAN_HANDLE (loose); 1/3 by default.
     * SetFanPadRun(): the straight run out of a pad before a curved fan turns (IU), 0 or more.
     */
    bool SetFanStyle( BRAID_FAN_PARAMS::STYLE aStyle );
    bool SetFanMinRadius( int aRadius );
    bool SetFanStagger( double aStagger );
    bool SetFanHandle( double aHandle );
    bool SetFanPadRun( int aRun );

    static constexpr double MAX_FAN_STAGGER = 0.9;
    static constexpr double MIN_FAN_HANDLE = 0.1;
    static constexpr double MAX_FAN_HANDLE = 0.5;

    /**
     * The pad entry numbers (BRAID_FAN_PARAMS), each a part of FanParams(), the panel's to set.
     * Each rebuilds and is one edit step while editing; false for no change.  Out of range is
     * clamped.
     *
     * SetViaFan(): the nets that change layer at an end planned together in staggered rows
     *     (m_viaFan); off, each net's via found on its own.
     * SetViaFanRows(): the most rows the via fan takes, 1 to MAX_VIA_FAN_ROWS.
     * SetViaFanShifts(): how many more times the rows are tried toward the body when they do not
     *     fit by the pads, 0 to MAX_VIA_FAN_SHIFTS.
     * SetViaFanMargin(): room kept beyond the spacing between the via fan's vias (IU), 0 or more.
     * SetViaFanCandidates(): how many of the best patterns are scored further, 1 to
     *     MAX_VIA_FAN_CANDIDATES.
     * SetEscapeSpots(): spots tried around a pad with no clean way in for a via beside it (the
     *     dog-bone), 0 (none) to MAX_ESCAPE_SPOTS.
     * SetViaInPad(): a via in the pad itself when nothing beside it is free.
     * SetFacingRows(): two rows facing each other close by joined pad to pad, no body.
     */
    bool SetViaFan( bool aOn );
    bool SetViaFanRows( int aRows );
    bool SetViaFanShifts( int aShifts );
    bool SetViaFanMargin( int aMargin );
    bool SetViaFanCandidates( int aCandidates );
    bool SetEscapeSpots( int aSpots );
    bool SetViaInPad( bool aOn );
    bool SetFacingRows( bool aOn );

    /// The copper as arcs and lines where the curves are, or as chords (BRAID_FAN_PARAMS::
    /// m_arcs).  One edit step.
    bool SetArcs( bool aOn );

    static constexpr int MAX_VIA_FAN_ROWS = 4;
    static constexpr int MAX_VIA_FAN_SHIFTS = 40;
    static constexpr int MAX_VIA_FAN_CANDIDATES = 24;
    static constexpr int MAX_ESCAPE_SPOTS = 8;

    /// The fans' tightest bend in use (IU): as asked, or the body's own (the track pitch).
    int FanMinRadius() const;

    /**
     * The least radius the bundle's corners are rounded to (IU, BRAID_BUNDLE::PARAMS::
     * m_minCornerRadius): 0 (the default) is the bundle's own (OwnBendRadius()), and less than
     * that is raised to it (the status says so).  Rebuilds; one edit step while editing.  False
     * for no change.
     */
    bool SetMinBendRadius( int aRadius );

    /// The least bend radius asked for (0: the bundle's own).
    int MinBendRadiusAsked() const { return m_minBendRadius; }

    /// The bundle's own corner radius, half its width plus a pitch: the least there is.  0
    /// without a bundle.
    int OwnBendRadius() const;

    /// The steepest and gentlest crossing slope SetCrossingSlope() takes; beyond is clamped.
    static constexpr double MIN_CROSSING_SLOPE = 0.15;
    static constexpr double MAX_CROSSING_SLOPE = 0.9;

    /**
     * How quickly nets swap lanes in a stage (BRAID_BUNDLE::PARAMS::m_crossingSlope): the
     * crossing's steepest slope as a fraction of what the spacing allows.  0.9, the default and
     * the most, is the shortest crossing; less is longer.  Clamped to MIN_CROSSING_SLOPE ..
     * MAX_CROSSING_SLOPE.  Rebuilds; one edit step while editing.  False for no change.
     */
    bool SetCrossingSlope( double aSlope );

    /// The crossing slope in use (clamped).
    double CrossingSlope() const { return m_crossingSlope; }

    /**
     * The straight lead a stage window keeps before and after its vias beyond what keeps the
     * crossing clear of them (IU, BRAID_BUNDLE::PARAMS::m_crossingLead), 0 or more.  Rebuilds;
     * one edit step while editing.  False for no change.
     */
    bool SetCrossingLead( int aLead );

    int CrossingLead() const { return m_crossingLead; }

    /**
     * One end of the bundle that arriving from the other side would make cheaper: the pad row
     * met from its other side reverses the lane order there, and the plan with that order needs
     * fewer stage vias.  Plan arithmetic only (BRAID_PLAN, automatic groups), no geometry.
     */
    struct ARRIVAL_HINT
    {
        bool m_atEnd = false;       ///< The end pads; false for the start pads.
        int  m_vias = 0;            ///< BRAID_PLAN's stage vias with the orders as they are.
        int  m_mirroredVias = 0;    ///< With that end's order reversed.
    };

    /// Each end where arriving from the other side would need fewer stage vias; usually none.
    std::vector<ARRIVAL_HINT> ArrivalHints() const;

    /**
     * An underpass that going round the end of its crossing track would avoid: every front
     * layer track the bundle passes under there ends (no other track joined at that end) within
     * UNDERPASS_HINT_WIDTHS bundle widths of the bundle's edge, all on the same side.
     */
    struct UNDERPASS_HINT
    {
        int        m_underpass = -1;    ///< Index into Bundle()->Underpasses().
        VECTOR2I   m_at;                ///< Where the (first) crossing track crosses the spine.
        int        m_vias = 0;          ///< What the underpass costs: two vias per net.
        NET_HANDLE m_net = nullptr;     ///< The crossing track's net.
        VECTOR2I   m_trackEnd;          ///< Its end near the bundle.
        double     m_endDistance = 0.0; ///< From the bundle's edge to that end (IU).
        int        m_tracks = 0;        ///< Crossing tracks in the underpass.
    };

    static constexpr double UNDERPASS_HINT_WIDTHS = 3.0;

    std::vector<UNDERPASS_HINT> UnderpassHints() const;

    /// The hints in words, label and text, as Status() gives them; empty when there are none.
    std::vector<std::pair<wxString, wxString>> HintText() const;

    /// Probe answers given by the cache and asked of the world, since the placement began.
    int ProbeCacheHits() const { return m_cacheHits; }
    int ProbeCacheMisses() const { return m_cacheMisses; }

    /// A diving net's regroup handle: its dive via.
    struct REGROUP_HANDLE
    {
        NET_HANDLE m_net = nullptr;
        VECTOR2I   m_pos;
    };

    /**
     * The regroup handles, in start-lane order: the dive via of each diving net that has at
     * least one open regrouping besides the one it is in (a net with none has nothing to drag
     * to, so no handle).  Knowing which are open takes building them (BeginRegroup()), so the
     * answer is kept until the bundle on show changes.  Empty while a regroup is in hand.
     */
    std::vector<REGROUP_HANDLE> RegroupHandles();

    /// One regrouping of the grabbed net, built.
    struct REGROUP_OPTION
    {
        BRAID_PLAN::REGROUP m_regroup;        ///< In bundle nets; the plan's costs.
        int                 m_stage = -1;     ///< The stage of the bundle it was grabbed in that
                                              ///< is its drop target: JOIN, the joined group's;
                                              ///< CURRENT, the net's own; else -1.
        bool                m_dives = false;  ///< Does the grabbed net dive in it?
        int                 m_vias = 0;       ///< The built bundle's vias, underpasses included.
        int                 m_stages = 0;
        bool                m_fits = false;
        int                 m_bodyCollisions = 0;
        bool                m_available = false;   ///< May be chosen: the current one always;
                                                   ///< another when its bundle was built, its
                                                   ///< body is clear and it has no problem
                                                   ///< the current bundle does not have.
        wxString            m_why;            ///< Why not, in words; empty when available.
        std::vector<double> m_nudges;         ///< The stage nudges it carries (remapped).
        double              m_ms = 0.0;       ///< Building it, collision count included.
    };

    /**
     * Start regrouping aNet (while editing): build every option (RegroupOptions()), the current
     * one first and chosen.  False when not editing, no bundle, or aNet is not a bundle net.
     */
    bool BeginRegroup( NET_HANDLE aNet );

    bool IsRegrouping() const { return !m_regroupOptions.empty(); }

    NET_HANDLE RegroupNet() const { return m_regroupNet; }

    /// The grabbed net's index among the bundle nets, or -1.
    int RegroupNetIndex() const;

    const std::vector<REGROUP_OPTION>& RegroupOptions() const { return m_regroupOptions; }

    /// The bundle as it was when the regroup began: where the drop targets are.
    const BRAID_BUNDLE* RegroupBase() const;

    /**
     * The option whose drop target aP is over, open or not, or -1 for none: over a stage's
     * window on the bundle (within aReach of its spine), that stage (joined, or the net's own:
     * the current plan); over the bundle away from every stage, a stage of its own; off the
     * bundle, staying on the front layer.  Targets are the regroup's base bundle's.
     */
    int RegroupAt( const VECTOR2I& aP, int aReach ) const;

    /// A point over option aIndex's drop target, the inverse of RegroupAt(); false for none.
    bool RegroupDropPoint( int aIndex, int aReach, VECTOR2I& aP ) const;

    /**
     * The drag is at aP: show the option whose target it is over (RegroupAt()) when that one
     * is open, else the current one.  Returns the option chosen.
     */
    int DragRegroupTo( const VECTOR2I& aP, int aReach );

    /// The option under the cursor at the last DragRegroupTo(), open or not; -1 for none.
    int RegroupHover() const { return m_regroupHover; }

    /// Option aIndex in plain words: "stay as is", "join stage 2", "dive alone (a new stage)"
    /// or "stay on F.Cu" (the front layer).
    wxString RegroupWords( int aIndex ) const;

    /**
     * Show option aIndex and make it the plan (its groups hand-made, its nudges); no rebuild.
     * False for an unavailable or unknown option.
     */
    bool ChooseRegroup( int aIndex );

    int ChosenRegroup() const { return m_regroupChosen; }

    /// End the drag: keep the chosen option, or with aKeep false go back to the current one.
    void EndRegroup( bool aKeep );

    /// Milliseconds BeginRegroup() took, every option built.
    double LastRegroupMs() const { return m_regroupMs; }

    /// True when hand-made groups are set (by a regroup) and the bundle uses them.
    bool UsesHandMadeGroups() const;

    /// True when hand-made groups are set but do not fit the spine's net order as it is.
    bool HandMadeGroupsDropped() const;

    /// The plan in words: the front layer nets, then each group in stage order.
    wxString PlanText() const;

    /// A bundle piece that collides with something on the board or in the bundle.
    struct COLLISION
    {
        bool             m_body;       ///< A body piece hitting the board or another body piece;
                                       ///< false for fan pieces and for whatever only they hit.
        bool             m_fan;        ///< A fan piece (milestone 8).
        NET_HANDLE       m_net;
        ITEM::PnsKind    m_kind;       ///< SEGMENT_T or VIA_T.
        int              m_layer;      ///< SEGMENT_T only.
        SEG              m_seg;        ///< SEGMENT_T: the segment; VIA_T: A == B, the via.
        ITEM::PnsKind    m_obstacleKind;   ///< What it hits.
        NET_HANDLE       m_obstacleNet;
        BOARD_ITEM*      m_obstacleParent; ///< Null for another bundle piece.
        PNS_LAYER_RANGE  m_obstacleLayers;
    };

    /**
     * Bundle pieces (track segments and vias, fans included) that collide with the board or
     * with another bundle net, after the last rebuild.  Counted on first asking after a
     * rebuild, not by the rebuild itself: on a busy board the count costs more than the bundle.
     */
    int Collisions() const { return (int) CollisionList().size(); }

    /// Fan pieces that collide (milestone 8): the fans draw only what came clean, so none.
    int FanCollisions() const;

    /// (milestone 8) The nets left out at an end, in words: "A3: no clear path to its pad".
    std::vector<wxString> FanGapText() const;

    /// Body pieces that collide with the board or with another net's body piece.
    int BodyCollisions() const;

    const std::vector<COLLISION>& CollisionList() const;

    /// True when the collisions of the bundle on show have been counted (CollisionList()).
    bool CollisionsCounted() const { return m_collisionsCounted; }

    /**
     * What the user is told while editing a bundle, as label and text pairs for the message
     * panel: the bundle (nets, vias, stages, detours), its problems in words, and the
     * collision count.  With aCountCollisions false the count is not made; the last one made
     * is shown, marked as such, unless it is still current.  While editing, the first line
     * says so and how to accept.  Empty without a bundle.
     */
    std::vector<std::pair<wxString, wxString>> Status( bool aCountCollisions = true ) const;

    /**
     * How the words (Status(), the hints, the problems) show a length: aIU with its unit, in
     * aMmDigits decimals were it in millimetres (other units scale them).  Set by the router
     * tool to the frame's units; millimetres without one.
     */
    using LENGTH_TEXT = std::function<wxString( double aIU, int aMmDigits )>;

    void SetLengthText( LENGTH_TEXT aText ) { m_lengthText = std::move( aText ); }

    /// aIU as the words show it (SetLengthText()).
    wxString LengthText( double aIU, int aMmDigits ) const;

    /**
     * aIU in aUnits with its unit: millimetres in aMmDigits decimals, mils two fewer (whole
     * mils for one), inches one more; "0.200 mm", "7.9 mils", "0.0079 in".
     */
    static wxString LengthIn( EDA_UNITS aUnits, double aIU, int aMmDigits );

    /**
     * Why the bundle may not be committed as it is, in words; empty when it may.  A bundle
     * any piece of which collides with the board or with itself (Collisions(), counted here if
     * it was not yet; fans included) is refused, as is one whose body runs past the spine's end
     * for want of room for its stages (OVERRUN), one with an end pad on neither of its layers,
     * and one left on show from before an edit that gave no bundle.  Nets left out by the fans
     * are not refused: they stay ratsnest (the status names them).  Committing a refused bundle
     * (CommitPlacement(), or FixRoute finishing while editing) does nothing and editing goes on.
     */
    wxString CommitRefusal() const;

    /**
     * What the preview marks as colliding, drawn as collision markers: per stretch blocked on
     * both layers, each lane through it; and, once the collisions are counted, every body piece
     * that collides.  Rebuilt with the bundle; the braid mode skips the router's own marking.
     */
    const std::vector<LINE>& Marks() const { return m_marks; }

    /// True when the bundle on show is the last one an edit left, the spine as it is giving
    /// none (no length, or no net with a pad to reach).
    bool IsBundleStale() const { return m_bundleStale; }

    /// Milliseconds the last rebuild took: the bundle with its obstacle probes, and the
    /// collision count after it (zero until counted).
    double LastBundleMs() const { return m_bundleMs; }
    double LastCollisionMs() const { return m_collisionMs; }

    // ---- Peel-offs: nets leaving along the way ----

    using NARROWING = BRAID_BUNDLE::PARAMS::PEEL_PARAMS::NARROWING;

    /**
     * Nets leave along the way (on by default): each net's destination is its pad beside the
     * spine that the spine passes first (within DestinationReach() of it), else as before its
     * pad nearest the spine's end; a net whose destination is beside the spine peels off there
     * (BRAID_BUNDLE::PARAMS::m_peel).  Off, every net rides to its pad nearest the spine's end,
     * the bundle as it was before peel-offs.  Rebuilds; one edit step while editing.  False for
     * no change.
     */
    bool SetPeelOffs( bool aOn );

    /**
     * One layer change of the whole bundle: at aAt (IU along the bundle's rounded spine) every
     * net vias to the other layer and carries on there to its pads; unset, none.  One edit step
     * while editing (in the edit history: undo and redo take it back and bring it again); false
     * for no change.  The GUI's handle is a pill on the spine there (dragged along it,
     * double-clicked away); V over the bundle puts one at the cursor, and the panel's "Change
     * layer" puts one half way.  The driver's "layer_change" step sets it.
     */
    bool SetLayerChange( std::optional<double> aAt );

    std::optional<double> LayerChangeAsked() const { return m_layerChange; }
    bool PeelOffs() const { return m_peelOffs; }

    /// What the nets still in the bundle do where one leaves (BRAID_BUNDLE).  Rebuilds; one
    /// edit step while editing.  False for no change.
    bool SetNarrowing( NARROWING aNarrowing );
    NARROWING Narrowing() const { return m_narrowing; }

    /**
     * Same-side exits at least this far apart along the spine (IU); 0 (the default) is three
     * track pitches.  Rebuilds; one edit step while editing.  False for no change.
     */
    bool SetPeelLength( int aLength );
    int  PeelLengthAsked() const { return m_peelLength; }

    /// The peel length in use (IU): as asked, or the bundle's own.
    int PeelLength() const;

    /// How near the spine a pad must lie to be a destination along the way (IU).
    static constexpr int DEFAULT_DESTINATION_REACH = 12000000;

    bool SetDestinationReach( int aReach );
    int  DestinationReach() const { return m_destReach; }

    /**
     * End pads in a row alongside the spine's last stretch (BRAID_BUNDLE::PARAMS::PEEL_PARAMS::
     * m_rowAlongside, m_rowPads, m_rowAngle): on (the default), at least RowPads() of them within
     * RowAngle() degrees of the spine there drop off one by one by the side, as peel-offs, not
     * into an end fan.  Each rebuilds and is one edit step while editing; false for no change.
     * The count is at least 2, the angle MIN_ROW_ANGLE to MAX_ROW_ANGLE degrees.
     */
    bool SetRowAlongside( bool aOn );
    bool SetRowPads( int aPads );
    bool SetRowAngle( double aDegrees );

    bool   RowAlongside() const { return m_rowAlongside; }
    int    RowPads() const { return m_rowPads; }
    double RowAngle() const { return m_rowAngle; }

    static constexpr double MIN_ROW_ANGLE = 5.0;
    static constexpr double MAX_ROW_ANGLE = 85.0;

    /// Where a net leaves, as the user asks: where the router puts it, at the spine's end, or
    /// at an arclength along the bundle's rounded spine.
    enum class EXIT_AT
    {
        AUTO,
        END,
        ALONG
    };

    /**
     * Ask net aNet to leave as aAt says (ALONG: at aS along the bundle's rounded spine, which it
     * takes as near as the order of its side's exits allows).  One edit step while editing.
     * False for no change, a net not in the bundle, or ALONG for a net riding to the end.
     */
    bool SetExit( NET_HANDLE aNet, EXIT_AT aAt, double aS = 0.0 );

    /// Each bundle net's destination: the pad it is built to, and whether it lies along the way.
    struct DESTINATION
    {
        ITEM*    m_pad = nullptr;
        VECTOR2I m_pos;
        bool     m_beside = false;   ///< Chosen as the first pad beside the spine.
        bool     m_toEnd = false;    ///< The user sent the net to the end.
        bool     m_joined = false;   ///< Already joined to its start pad by copper (the net is
                                     ///< routed: no other pad was left).
    };

    /// By bundle net index, for the bundle on show.
    const std::vector<DESTINATION>& Destinations() const { return m_dests; }

    /// A pad in words: "J7 pad 3 (C2)".
    wxString PadWords( const ITEM* aPad ) const { return padText( aPad ); }

    /// (trial 2, finding 4) Why facing rows did not go pad to pad, in words; empty when they did
    /// or were not tried.
    wxString DirectWhyText() const;

    /// A bundle net's name by its index ("#3" when it has none).
    wxString NetName( int aIndex ) const;

    /// What the exits cannot have, in words, with where (arclength) for the canvas marks.
    std::vector<std::pair<double, wxString>> ExitProblemText() const;

    /// The peel handle of a net leaving by a side: where it sits (just off the bundle's edge at
    /// its exit) and the stretch of spine it may be dragged along.
    struct PEEL_HANDLE
    {
        NET_HANDLE         m_net = nullptr;
        int                m_index = -1;     ///< Bundle net index.
        VECTOR2I           m_pos;
        double             m_s = 0.0;        ///< Its exit.
        double             m_lo = 0.0;       ///< The earliest it may go: not past the exit of
        double             m_hi = 0.0;       ///< its side before it; the latest, the next's.
        BRAID_EXITS::SIDE  m_side = BRAID_EXITS::SIDE::END;
    };

    /// One per net leaving by a side that may be dragged somewhere (along, or to the end).
    std::vector<PEEL_HANDLE> PeelHandles() const;

    /**
     * Start dragging aNet's exit (while editing, in an edit step): what it may snap to is worked
     * out from the bundle on show.  False for a net with no handle.
     */
    bool BeginPeelDrag( NET_HANDLE aNet );

    bool IsPeelDragging() const { return m_peelDragNet != nullptr; }

    NET_HANDLE PeelDragNet() const { return m_peelDragNet; }

    /**
     * The drag is at aP: the exit snaps to the legal spot along the spine nearest it (every
     * PEEL_SNAP_PITCHES track pitches, not past its side's exits before and after it), or, at
     * the spine's end or beyond, to the end; the bundle for each spot is built once and kept
     * for the drag.  True when the bundle on show changed.
     */
    bool DragPeelTo( const VECTOR2I& aP );

    static constexpr double PEEL_SNAP_PITCHES = 1.0;

    /// Where the drag has the exit: along (its arclength) or at the end.
    bool   PeelDragAtEnd() const { return m_peelDragEnd; }
    double PeelDragS() const { return m_peelDragS; }

    /// End the drag: keep where it went, or with aKeep false put the exit back.
    void EndPeelDrag( bool aKeep );

    /// The exits in words for the status: "P1 left 12.3 mm to U1 pad 1, ...".
    wxString ExitText() const;

    /// Nets of the bundle on show reaching both their pads (neither end left out).
    int ConnectedNets() const;

    /// A net whose destination lies further than DestinationReach() from the spine: not built.
    struct NOT_REACHED
    {
        NET_HANDLE m_net = nullptr;
        ITEM*      m_pad = nullptr;
        double     m_off = 0.0;    ///< Its distance from the spine as drawn (IU).
    };

    const std::vector<NOT_REACHED>& NotReached() const { return m_notReached; }

    /// Every net's destination in words: "P1 to U1 pad 1 (along the way), ..., B7 ends at R12
    /// pad 1, 31.0 mm from the spine: not reached".
    wxString DestinationText() const;

private:
    LENGTH_TEXT m_lengthText;   ///< How the words show a length; null: mm.

    struct BUNDLE_PAD
    {
        ITEM*      m_item;
        VECTOR2I   m_pos;
        NET_HANDLE m_net;
    };

    /// A probe of the world: a track (aSeg, layer) or a via (A == B, layer -1), for a net.
    struct PROBE_KEY
    {
        int m_ax, m_ay, m_bx, m_by, m_layer, m_net;

        bool operator==( const PROBE_KEY& aOther ) const
        {
            return m_ax == aOther.m_ax && m_ay == aOther.m_ay && m_bx == aOther.m_bx
                   && m_by == aOther.m_by && m_layer == aOther.m_layer && m_net == aOther.m_net;
        }
    };

    struct PROBE_KEY_HASH
    {
        size_t operator()( const PROBE_KEY& aKey ) const
        {
            size_t h = 1469598103934665603ULL;

            for( int v : { aKey.m_ax, aKey.m_ay, aKey.m_bx, aKey.m_by, aKey.m_layer, aKey.m_net } )
                h = ( h ^ (size_t) (unsigned) v ) * 1099511628211ULL;

            return h;
        }
    };

    /// What every cached probe answer depends on besides the world; a change drops the cache.
    struct PROBE_CONTEXT
    {
        int                     m_width = 0;
        int                     m_clearance = 0;
        int                     m_viaDiameter = 0;
        int                     m_viaDrill = 0;
        VIATYPE                 m_viaType = VIATYPE::THROUGH;
        std::vector<NET_HANDLE> m_nets;
        std::set<const ITEM*>   m_ownPads;

        bool operator==( const PROBE_CONTEXT& aOther ) const
        {
            return m_width == aOther.m_width && m_clearance == aOther.m_clearance
                   && m_viaDiameter == aOther.m_viaDiameter && m_viaDrill == aOther.m_viaDrill
                   && m_viaType == aOther.m_viaType && m_nets == aOther.m_nets
                   && m_ownPads == aOther.m_ownPads;
        }
    };

    /// What is on show: the bundle and everything made from it.
    struct SHOWN
    {
        std::shared_ptr<BRAID_BUNDLE> m_bundle;
        LAYERS                        m_layers;
        std::vector<NET_HANDLE>       m_nets;
        std::vector<LINE>             m_lines;
        std::vector<LINE>             m_marks;
        std::vector<COLLISION>        m_collisions;
        bool                          m_counted = false;
        wxString                      m_lastCollisions;
        bool                          m_stale = false;
        double                        m_bundleMs = 0.0;
        double                        m_collisionMs = 0.0;
        std::vector<DESTINATION>      m_dests;
        std::vector<NOT_REACHED>      m_notReached;
    };

    SHOWN takeShown();
    void  putShown( SHOWN aShown );

    /// A copy of what is on show; nothing is taken.
    SHOWN copyShown() const;

    /// An edit's state: what it changes, and the bundle it showed.
    struct EDIT_STATE
    {
        std::vector<VECTOR2I>                               m_spine;
        std::vector<double>                                 m_nudges;
        std::optional<std::vector<std::vector<NET_HANDLE>>> m_groups;
        std::optional<int>                                  m_other;
        int                                                 m_laneGap = 0;
        int                                                 m_width = 0;     ///< Asked for.
        int                                                 m_viaDiameter = 0;
        int                                                 m_viaDrill = 0;
        double                                              m_rampSlope = 1.0;
        bool                                                m_uniform = false;
        BRAID_FAN_PARAMS                                    m_fan;
        int                                                 m_minBendRadius = 0;
        double                                              m_crossingSlope = 0.9;  ///< Asked.
        int                                                 m_crossingLead = 0;
        bool                                                m_peelOffs = true;
        NARROWING                                           m_narrowing = NARROWING::FAR_EDGE;
        int                                                 m_peelLength = 0;
        int                                                 m_destReach = 0;
        std::map<NET_HANDLE, double>                        m_peelNudges;
        std::set<NET_HANDLE>                                m_peelToEnd;
        std::optional<bool>                                 m_throughOnly;
        std::optional<double>                               m_layerChange;
        bool                                                m_rowAlongside = true;
        int                                                 m_rowPads = 3;
        double                                              m_rowAngle = 30.0;
        SHOWN                                               m_shown;
    };

    EDIT_STATE editState() const;

    /// True when aState's spine, nudges and groups are the ones in use now.
    bool sameEdit( const EDIT_STATE& aState ) const;

    void restoreEdit( const EDIT_STATE& aState );

    /// Start the history over from the state as it is.
    void resetHistory();

    /// After an edit made on its own (no step open, no regroup in hand): one history step.
    void editDone();

    /// Record a history step if the state changed since the last one.
    bool checkpoint();

    /// The stage nudges of aGroups (in bundle nets) carried over from the bundle on show.
    std::vector<double> remapNudges( const std::vector<std::vector<int>>& aGroups,
                                     int aNet ) const;

    /// The spine as it would be committed now.
    std::vector<VECTOR2I> spinePoints( bool aWithHead ) const;

    /**
     * Rebuild m_bundle and its preview lines from the spine (with or without the head).  While
     * editing, a spine that gives no bundle keeps the last one on show, marked stale.
     */
    void buildBundle( bool aWithHead );

    /**
     * buildBundle()'s work, with no bundle at all when the spine gives none.  aPrevious, the
     * bundle on show before, lends its fans where their ends did not change.
     */
    void buildFresh( bool aWithHead, const BRAID_BUNDLE* aPrevious = nullptr );

    /// Walk a fan piece around what is in its way (BRAID_BUNDLE::PARAMS::m_fanWalk).
    SHAPE_LINE_CHAIN walkFan( const SHAPE_LINE_CHAIN& aPath, int aLayer, int aNet,
                              const std::vector<BRAID_BUNDLE::COPPER>& aOthers,
                              const LAYERS& aLayers ) const;

    /// The marks for a stretch blocked on both layers, per lane.
    void markBlocked();

    /**
     * The pad of aNet, other than aExcept, nearest aNear: of those reaching layer aLayer when
     * there is one, else of all.  False if the net has none.
     */
    bool findEndPad( NET_HANDLE aNet, const ITEM* aExcept, const VECTOR2I& aNear, int aLayer,
                     VECTOR2I& aPos, ITEM** aItem = nullptr, int aOther = -1 ) const;

    /// A pad as the bundle's fans see it: its copper, and which of the bundle's layers it is on.
    BRAID_BUNDLE::PAD_END padEnd( const ITEM* aPad, int aIndex, const LAYERS& aLayers ) const;

    /// The bundle's layers as the pads, the layer pair and the choice give them now.
    LAYERS workOutLayers() const;

    /// The copper layer count of the board (PNS layers 0 .. count - 1).
    int layerCount() const;

    /// A pad in words: "J7 pad 3 (C2)".
    wxString padText( const ITEM* aPad ) const;

    /// Put the whole bundle into a fresh branch and commit it to the board.
    bool commitBundle( bool aWithHead );

    /**
     * Work out the rules' minimums for the bundle nets and the sizes in use (m_width,
     * m_viaDiameter, m_viaDrill) from the sizes and what is asked for.  No rebuild.
     */
    void applySizes();

    /**
     * (trial finding 5) The clearances between the bundle nets as the rule resolver gives them
     * (custom rules too) on aLayers: m_clearance (track to track) and m_viaClearance (a via to
     * a track or a via), each the largest over the pairs of bundle nets and never less than the
     * sizes' clearance.  Worked out again only when the nets, layers or sizes changed.
     */
    void rulesBetweenNets( const LAYERS& aLayers );

    /// The sizes in words, with what was raised to the rules: for the status.
    wxString sizesText() const;

    /// Fill m_collisions from the current bundle.
    void countCollisions() const;

    /// The track as it would be committed now: the fixed spine plus the head.
    LINE buildLine( bool aWithHead ) const;

    /// Rebuild the preview branch from the current spine and head.
    void rebuildBranch();

    /// Put the spine into a fresh branch and commit it to the board.
    bool commitSpine( bool aWithHead );

    NODE*                 m_world;
    NODE*                 m_branch;
    std::vector<VECTOR2I> m_spine;
    LINE                  m_currentTrace;
    VECTOR2I              m_head;
    NET_HANDLE            m_net;
    int                   m_layer;
    int                   m_width;
    int                   m_clearance;
    int                   m_viaDiameter;
    int                   m_viaDrill;
    VIATYPE               m_viaType;
    bool                  m_idle;

    std::vector<BUNDLE_PAD>       m_bundlePads;
    std::optional<double>            m_layerChange;   ///< SetLayerChange().
    std::vector<std::pair<int, int>> m_pairs;     ///< Differential pairs, bundle nets.
    int                              m_pairGap = 0;
    std::vector<NET_HANDLE>       m_bundleNets;    ///< Bundle net index -> net, this bundle.
    std::shared_ptr<BRAID_BUNDLE> m_bundle;
    LAYERS                        m_bundleLayers;  ///< The layers m_bundle was built on.
    std::optional<int>            m_otherChosen;   ///< The other layer, when chosen.
    SIZES_SETTINGS                m_pairSizes;     ///< The sizes last given: the layer pair.
    std::vector<LINE>             m_bundleLines;   ///< Preview: one line per track piece.
    mutable std::vector<COLLISION> m_collisions;
    mutable bool                  m_collisionsCounted;
    mutable wxString              m_lastCollisions;   ///< The last count, in words.
    mutable std::vector<LINE>     m_marks;
    bool                          m_bundleStale;
    double                        m_bundleMs;
    mutable double                m_collisionMs;

    bool                          m_editing;
    std::vector<double>           m_stageNudges;

    /// The detours of the bundle last on show, as hints for the next rebuild (hysteresis).
    std::vector<BRAID_BUNDLE::PARAMS::DETOUR_HINT> m_detourHints;

    /// Hand-made groups, set by a regroup; kept as a wish while the spine gives an order they
    /// do not fit.
    std::optional<std::vector<std::vector<NET_HANDLE>>> m_groups;

    NET_HANDLE                    m_regroupNet;
    std::vector<REGROUP_OPTION>   m_regroupOptions;
    std::vector<SHOWN>            m_regroupShown;     ///< Per option, what it shows.
    int                           m_regroupChosen;
    std::optional<std::vector<std::vector<NET_HANDLE>>> m_regroupGroupsBefore;
    std::vector<double>           m_regroupNudgesBefore;
    double                        m_regroupMs;
    int                           m_regroupHover;

    /// RegroupHandles() as last worked out; valid until the bundle on show changes.
    std::vector<REGROUP_HANDLE>   m_regroupHandles;
    bool                          m_regroupHandlesValid;

    /// Edit history: the states before each step, the states undone, and the state the last
    /// step left (what an open step started from).
    std::vector<EDIT_STATE>       m_undo;
    std::vector<EDIT_STATE>       m_redo;
    EDIT_STATE                    m_editBase;
    bool                          m_stepOpen;

    PROBE_CONTEXT                                       m_probeContext;
    std::unordered_map<PROBE_KEY, bool, PROBE_KEY_HASH> m_probeCache;
    int                                                 m_cacheHits;
    int                                                 m_cacheMisses;
    bool                                                m_probeCaching;
    bool                                                m_shortCuts;
    bool                                                m_uniformPitch;
    bool                                                m_commitLeftOut = false;
    BRAID_FAN_PARAMS                                    m_fanParams;
    int                                                 m_laneGap;

    // Sizes: what the sizes give, what is asked for (0: the sizes'), the rules' minimums for
    // the bundle nets.  m_width, m_viaDiameter and m_viaDrill are the ones in use.
    int                                                 m_sizesWidth = 0;
    int                                                 m_sizesViaDiameter = 0;
    int                                                 m_sizesViaDrill = 0;
    int                                                 m_widthAsked = 0;
    int                                                 m_viaDiameterAsked = 0;
    int                                                 m_viaDrillAsked = 0;
    int                                                 m_minWidth = 0;
    int                                                 m_minViaDiameter = 0;
    int                                                 m_minViaDrill = 0;
    int                                                 m_minAnnular = 0;

    // (trial findings 3, 5) The sizes' clearance, the via clearance in use, each bundle net's
    // class width when the classes differ (empty when they agree), and what the clearances were
    // last worked out for
    int                                                 m_sizesClearance = 0;
    int                                                 m_viaClearance = 0;
    std::map<NET_HANDLE, int>                           m_netWidths;
    std::vector<intptr_t>                               m_rulesKey;

    // (trial finding 17) Through vias only: as asked (unset: as the board), and whether the
    // board has a blind or buried via anywhere
    std::optional<bool>                                 m_throughOnlyAsked;
    bool                                                m_boardHasBlind = false;
    int                                                 m_holeClearance = 0;   ///< The board's
                                                                               ///< hole to hole.
    double                                              m_rampSlope = 1.0;
    double                                              m_rampSlopeAsked = 1.0;
    int                                                 m_minBendRadius = 0;
    double                                              m_crossingSlope = MAX_CROSSING_SLOPE;
    double                                              m_crossingSlopeAsked = MAX_CROSSING_SLOPE;
    int                                                 m_crossingLead = 0;

    /// The hints last traced, so a hint is traced once, not every frame.
    mutable wxString                                    m_hintsTraced;

    // Peel-offs
    bool                                                m_peelOffs = true;
    NARROWING                                           m_narrowing = NARROWING::FAR_EDGE;
    int                                                 m_peelLength = 0;
    int                                                 m_destReach = DEFAULT_DESTINATION_REACH;
    bool                                                m_rowAlongside = true;
    int                                                 m_rowPads = 3;
    double                                              m_rowAngle = 30.0;
    std::map<NET_HANDLE, double>                        m_peelNudges;   ///< Asked, per net.
    std::set<NET_HANDLE>                                m_peelToEnd;    ///< Sent to the end.
    std::vector<DESTINATION>                            m_dests;        ///< Of the bundle on show.
    std::vector<NOT_REACHED>                            m_notReached;   ///< Of the bundle on show.

    // A peel drag: the net, the bundle it began from, each spot's bundle built so far
    NET_HANDLE                                          m_peelDragNet = nullptr;
    std::shared_ptr<BRAID_BUNDLE>                       m_peelDragBase;
    PEEL_HANDLE                                         m_peelDragHandle;
    double                                              m_peelDragWanted = 0.0;
    std::map<long long, SHOWN>                          m_peelDragShown;   ///< By spot; -1 end.
    std::map<NET_HANDLE, double>                        m_peelDragNudgesBefore;
    std::set<NET_HANDLE>                                m_peelDragToEndBefore;
    bool                                                m_peelDragEnd = false;
    double                                              m_peelDragS = 0.0;
    long long                                           m_peelDragSpot = 0;

    /**
     * The pad of aNet, other than aExcept, that is its destination along aSpine: with peel-offs,
     * the first the spine passes of those within DestinationReach() of it (pads on the front
     * layer before others); else, or when none is, findEndPad()'s.  aBeside says which.
     */
    bool findDestination( NET_HANDLE aNet, const ITEM* aExcept,
                          const std::vector<VECTOR2I>& aSpine, const LAYERS& aLayers,
                          VECTOR2I& aPos, ITEM** aItem, bool& aBeside ) const;

    /// How far from the spine as drawn a pad at aPos may lie and be a destination: the
    /// destination reach; past the spine's end, that and half the start pads' span (the end's
    /// row is as tall as the start's: its outer pads lie that much further from a spine drawn
    /// a little off its middle, and are the bundle's end all the same).
    double destinationReachAt( const std::vector<VECTOR2I>& aSpine, const VECTOR2I& aPos ) const;

    /// A pad that can be no destination for the net leaving aStart: aStart itself, a pad on
    /// the same part (a twin), one aConnected holds (already joined by copper), or no pad.
    bool notDestination( const ITEM* aStart, const ITEM* aPad,
                         const std::set<const ITEM*>& aConnected ) const;

    /// findEndPad() among the pads not in aConnected.
    bool findEndPadOf( NET_HANDLE aNet, const ITEM* aExcept, const VECTOR2I& aNear, int aLayer,
                       VECTOR2I& aPos, ITEM** aItem, int aOther,
                       const std::set<const ITEM*>& aConnected ) const;

    /// The pads the copper touching aStart already joins to it (through the world's joints).
    std::set<const ITEM*> connectedPads( const ITEM* aStart ) const;

    /// Set a peel-off value: rebuild and an edit step.
    void peelChanged( const wxString& aWhat );

    /// Set aFan as the fans' shape: rebuild and an edit step; false when it is the same.
    bool setFan( const BRAID_FAN_PARAMS& aFan, const wxString& aWhat );
};

}

#endif // __PNS_BRAID_PLACER_H
