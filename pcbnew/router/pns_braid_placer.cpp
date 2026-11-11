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

#include "pns_braid_placer.h"

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <set>

#include <wx/translation.h>

#include <board.h>
#include <board_design_settings.h>
#include <board_item.h>
#include <footprint.h>
#include <geometry/shape_line_chain.h>
#include <layer_ids.h>
#include <lset.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>

#include "braid_trace.h"
#include "pns_arc.h"

#include "pns_hole.h"
#include "pns_joint.h"
#include "pns_optimizer.h"
#include "pns_router.h"
#include "pns_segment.h"
#include "pns_sizes_settings.h"
#include "pns_solid.h"
#include "pns_topology.h"
#include "pns_utils.h"
#include "pns_walkaround.h"

namespace PNS {

/// Past this many cached probe answers the cache starts over, to bound its memory.
static constexpr size_t MAX_CACHED_PROBES = 200000;


/**
 * False when no clearance up to aReach can make aCandidate collide with aProbe: every shape a
 * collision test looks at (each item's own and its hole's) further apart than that.  The node
 * finds candidates by their bounding boxes inflated by its worst-case clearance; a long
 * diagonal probe's box holds many it could never touch, and each costs a clearance worked out
 * from the rules.  Skipping them changes no answer.
 */
static bool mayCollide( const ITEM* aCandidate, const ITEM* aProbe, int aReach )
{
    const SHAPE* probe[2] = { aProbe->Shape( -1 ), aProbe->Hole() ? aProbe->Hole()->Shape( -1 )
                                                                   : nullptr };
    const SHAPE* cand[2] = { aCandidate->Shape( -1 ), aCandidate->Hole()
                                                              ? aCandidate->Hole()->Shape( -1 )
                                                              : nullptr };

    if( !probe[0] || !cand[0] )
        return true;

    for( const SHAPE* p : probe )
    {
        for( const SHAPE* c : cand )
        {
            if( p && c && p->Collide( c, aReach ) )
                return true;
        }
    }

    return false;
}


BRAID_PLACER::BRAID_PLACER( ROUTER* aRouter ) :
        PLACEMENT_ALGO( aRouter ),
        m_world( nullptr ),
        m_branch( nullptr ),
        m_net( nullptr ),
        m_layer( 0 ),
        m_width( 0 ),
        m_clearance( 0 ),
        m_viaDiameter( 0 ),
        m_viaDrill( 0 ),
        m_viaType( VIATYPE::THROUGH ),
        m_idle( true ),
        m_collisionsCounted( false ),
        m_bundleStale( false ),
        m_bundleMs( 0.0 ),
        m_collisionMs( 0.0 ),
        m_editing( false ),
        m_regroupNet( nullptr ),
        m_regroupChosen( -1 ),
        m_regroupMs( 0.0 ),
        m_regroupHover( -1 ),
        m_regroupHandlesValid( false ),
        m_stepOpen( false ),
        m_cacheHits( 0 ),
        m_cacheMisses( 0 ),
        m_probeCaching( true ),
        m_shortCuts( true ),
        m_uniformPitch( false ),
        m_laneGap( 0 )
{
}


BRAID_PLACER::~BRAID_PLACER() = default;


void BRAID_PLACER::UpdateSizes( const SIZES_SETTINGS& aSizes )
{
    m_sizesWidth = aSizes.TrackWidth();
    m_sizesClearance = std::max( aSizes.Clearance(), aSizes.MinClearance() );
    m_clearance = m_sizesClearance;
    m_viaClearance = m_sizesClearance;
    m_rulesKey.clear();
    m_sizesViaDiameter = aSizes.ViaDiameter();
    m_sizesViaDrill = aSizes.ViaDrill();
    m_viaType = aSizes.ViaType();
    m_pairSizes = aSizes;

    // The sizes in use: the ones given, unless the bundle asks for others
    applySizes();

    if( !m_idle )
        rebuildBranch();
}


bool BRAID_PLACER::SetLayer( int aLayer )
{
    m_layer = aLayer;

    if( !m_idle )
        rebuildBranch();

    return true;
}


bool BRAID_PLACER::Start( const VECTOR2I& aP, ITEM* aStartItem )
{
    m_world = Router()->GetWorld();
    m_net = aStartItem ? aStartItem->Net() : nullptr;
    m_spine = { aP };
    m_head = aP;
    m_idle = false;
    m_editing = false;
    m_stageNudges.clear();
    m_detourHints.clear();
    m_groups.reset();
    m_otherChosen.reset();
    m_bundleLayers = LAYERS();
    m_regroupOptions.clear();
    m_regroupShown.clear();
    m_regroupChosen = -1;
    m_regroupHover = -1;
    m_regroupHandlesValid = false;
    m_undo.clear();
    m_redo.clear();
    m_stepOpen = false;

    // The world may have changed since the last placement: nothing of the last bundle carries
    // over, its fans included
    m_bundle.reset();
    m_bundleLines.clear();
    m_probeCache.clear();
    m_probeContext = PROBE_CONTEXT();
    m_cacheHits = 0;
    m_cacheMisses = 0;

    rebuildBranch();
    return true;
}


bool BRAID_PLACER::Move( const VECTOR2I& aP, ITEM* aEndItem )
{
    if( m_idle )
        return false;

    // While editing the spine is fixed and only the edits change the bundle
    if( m_editing )
        return true;

    m_head = aP;
    rebuildBranch();
    return true;
}


bool BRAID_PLACER::FixRoute( const VECTOR2I& aP, ITEM* aEndItem, bool aForceFinish )
{
    if( m_idle )
        return false;

    // While editing, only a finish does anything: it accepts the bundle
    if( m_editing )
        return aForceFinish && commitBundle( false );

    m_head = aP;

    // Snapping onto an item of our own net ends a single track there.  A bundle has many nets
    // and ends where the user says.
    const bool onTarget = !IsBundle() && aEndItem && m_net && aEndItem->Net() == m_net;

    if( !aForceFinish && !onTarget )
    {
        // Lay down another spine vertex and keep going
        if( m_spine.back() != aP )
            m_spine.push_back( aP );

        rebuildBranch();
        return false;
    }

    // A double-click or End finishes on the last fixed vertex; a target takes the head too.
    // A bundle is not committed yet: it is edited first, and accepted later.
    if( IsBundle() )
    {
        if( BeginEditing() )
            return false;

        commitBundle( false );
    }
    else
    {
        commitSpine( onTarget );
    }

    return true;
}


std::optional<VECTOR2I> BRAID_PLACER::UnfixRoute()
{
    if( m_idle || m_editing || m_spine.size() < 2 )
        return std::nullopt;

    m_spine.pop_back();
    rebuildBranch();
    return m_spine.back();
}


bool BRAID_PLACER::CommitPlacement()
{
    if( m_idle )
        return false;

    return IsBundle() ? commitBundle( false ) : commitSpine( false );
}


bool BRAID_PLACER::AbortPlacement()
{
    if( m_world )
        m_world->KillChildren();

    m_branch = nullptr;
    m_idle = true;
    m_editing = false;
    m_regroupOptions.clear();
    m_regroupShown.clear();
    m_regroupChosen = -1;
    m_regroupHover = -1;
    m_regroupHandlesValid = false;
    m_undo.clear();
    m_redo.clear();
    m_stepOpen = false;
    return true;
}


bool BRAID_PLACER::HasPlacedAnything() const
{
    return !m_idle && ( m_spine.size() >= 2 || m_head != m_spine.front() );
}


const ITEM_SET BRAID_PLACER::Traces()
{
    if( m_idle )
        return ITEM_SET();

    if( IsBundle() )
    {
        ITEM_SET set;

        for( LINE& line : m_bundleLines )
            set.Add( &line );

        return set;
    }

    m_currentTrace = buildLine( true );
    return ITEM_SET( &m_currentTrace );
}


const std::vector<NET_HANDLE> BRAID_PLACER::CurrentNets() const
{
    if( IsBundle() )
    {
        std::vector<NET_HANDLE> nets;

        for( const BUNDLE_PAD& pad : m_bundlePads )
            nets.push_back( pad.m_net );

        return nets;
    }

    return { m_net };
}


NODE* BRAID_PLACER::CurrentNode( bool aLoopsRemoved ) const
{
    return m_branch ? m_branch : m_world;
}


void BRAID_PLACER::GetModifiedNets( std::vector<NET_HANDLE>& aNets ) const
{
    if( IsBundle() )
    {
        for( const BUNDLE_PAD& pad : m_bundlePads )
            aNets.push_back( pad.m_net );
    }
    else if( m_net )
    {
        aNets.push_back( m_net );
    }
}


void BRAID_PLACER::SetBundlePads( const std::vector<ITEM*>& aPads )
{
    m_bundlePads.clear();

    std::set<NET_HANDLE> seen;

    for( ITEM* item : aPads )
    {
        if( !item || !item->OfKind( ITEM::SOLID_T ) || !item->Net() )
            continue;

        if( !item->Parent() || item->Parent()->Type() != PCB_PAD_T )
            continue;

        if( !seen.insert( item->Net() ).second )
            continue;

        m_bundlePads.push_back( { item, static_cast<SOLID*>( item )->Pos(), item->Net() } );
    }

    if( !IsBundle() )
    {
        m_bundlePads.clear();
        m_bundle.reset();
        m_bundleLines.clear();
    }

    // The rules' minimums are the bundle nets'
    applySizes();

    if( !m_idle )
        rebuildBranch();
}


std::vector<VECTOR2I> BRAID_PLACER::spinePoints( bool aWithHead ) const
{
    std::vector<VECTOR2I> pts = m_spine;

    if( aWithHead && !m_editing && m_head != m_spine.back() )
        pts.push_back( m_head );

    return pts;
}


bool BRAID_PLACER::notDestination( const ITEM* aStart, const ITEM* aPad,
                                   const std::set<const ITEM*>& aConnected ) const
{
    if( aPad == aStart || !aPad->Parent() || aPad->Parent()->Type() != PCB_PAD_T )
        return true;

    // A twin of the start pad on its own part (a castellated header's two pads of one net)
    // connects nothing new; nor does a pad the start pad's copper already reaches
    if( aStart && aStart->Parent() && aStart->Parent()->Type() == PCB_PAD_T )
    {
        const FOOTPRINT* own = static_cast<const PAD*>( aStart->Parent() )->GetParentFootprint();

        if( own && static_cast<const PAD*>( aPad->Parent() )->GetParentFootprint() == own )
            return true;
    }

    return aConnected.count( aPad ) > 0;
}


std::set<const ITEM*> BRAID_PLACER::connectedPads( const ITEM* aStart ) const
{
    std::set<const ITEM*> pads;

    if( !aStart || !m_world || aStart->AnchorCount() < 1 )
        return pads;

    const JOINT* joint = m_world->FindJoint( aStart->Anchor( 0 ), aStart );

    if( !joint )
        return pads;

    // Along the copper of the start pad's net that touches it, through the joints
    TOPOLOGY topology( m_world );

    for( const JOINT* j : topology.ConnectedJoints( joint ) )
    {
        for( const ITEM* item : j->LinkList() )
        {
            if( item->OfKind( ITEM::SOLID_T ) && item != aStart )
                pads.insert( item );
        }
    }

    return pads;
}


bool BRAID_PLACER::findEndPad( NET_HANDLE aNet, const ITEM* aExcept, const VECTOR2I& aNear,
                               int aLayer, VECTOR2I& aPos, ITEM** aItem, int aOther ) const
{
    // Of the pads its copper does not join to the start pad yet; a net already routed (every
    // other pad joined) takes them all, the status says so
    const std::set<const ITEM*> connected = connectedPads( aExcept );

    return findEndPadOf( aNet, aExcept, aNear, aLayer, aPos, aItem, aOther, connected )
           || ( !connected.empty()
                && findEndPadOf( aNet, aExcept, aNear, aLayer, aPos, aItem, aOther, {} ) );
}


bool BRAID_PLACER::findEndPadOf( NET_HANDLE aNet, const ITEM* aExcept, const VECTOR2I& aNear,
                                 int aLayer, VECTOR2I& aPos, ITEM** aItem, int aOther,
                                 const std::set<const ITEM*>& aConnected ) const
{
    std::set<ITEM*> items;
    m_world->AllItemsInNet( aNet, items, ITEM::SOLID_T );

    const std::set<const ITEM*>& connected = aConnected;

    bool   found = false;
    bool   reach = false;
    int    rank = 0;
    double best = 0.0;

    for( ITEM* item : items )
    {
        if( notDestination( aExcept, item, connected ) )
            continue;

        // Nearness first: a pad on the other layer only is reached by a via (the fans' hop); a
        // pad on neither layer only when there is no other.  The layer breaks a tie.
        const int  r = item->Layers().Overlaps( aLayer )                    ? 2
                       : ( aOther >= 0 && item->Layers().Overlaps( aOther ) ) ? 1
                                                                             : 0;
        const bool reachable = r > 0;

        if( found && reach && !reachable )
            continue;

        VECTOR2I pos = static_cast<SOLID*>( item )->Pos();
        double   dist = ( pos - aNear ).EuclideanNorm();

        // The items come ordered by address: a tie goes by layer, then position, the same
        // every time
        if( !found || ( reachable && !reach ) || dist < best
            || ( dist == best && ( r > rank
                                   || ( r == rank
                                        && std::tie( pos.x, pos.y ) < std::tie( aPos.x, aPos.y ) ) ) ) )
        {
            found = true;
            reach = reachable;
            rank = r;
            best = dist;
            aPos = pos;

            if( aItem )
                *aItem = item;
        }
    }

    return found;
}


double BRAID_PLACER::destinationReachAt( const std::vector<VECTOR2I>& aSpine,
                                         const VECTOR2I& aPos ) const
{
    double reach = m_destReach;

    if( aSpine.size() < 2 )
        return reach;

    const VECTOR2D last = VECTOR2D( aSpine.back() - aSpine[aSpine.size() - 2] );

    if( VECTOR2D( aPos - aSpine.back() ).Dot( last ) <= 0.0 )
        return reach;

    // Past the end: the start pads' half span more
    double span = 0.0;

    for( size_t i = 0; i < m_bundlePads.size(); i++ )
    {
        for( size_t j = i + 1; j < m_bundlePads.size(); j++ )
        {
            const ITEM* a = m_bundlePads[i].m_item;
            const ITEM* b = m_bundlePads[j].m_item;

            if( a && b && a->Kind() == ITEM::SOLID_T && b->Kind() == ITEM::SOLID_T )
            {
                const VECTOR2D d( static_cast<const SOLID*>( a )->Pos()
                                  - static_cast<const SOLID*>( b )->Pos() );

                span = std::max( span, d.EuclideanNorm() );
            }
        }
    }

    return reach + span / 2.0;
}


bool BRAID_PLACER::findDestination( NET_HANDLE aNet, const ITEM* aExcept,
                                    const std::vector<VECTOR2I>& aSpine, const LAYERS& aLayers,
                                    VECTOR2I& aPos, ITEM** aItem, bool& aBeside ) const
{
    aBeside = false;

    auto today =
            [&]()
            {
                return findEndPad( aNet, aExcept, aSpine.back(), aLayers.m_front, aPos, aItem,
                                   aLayers.m_other );
            };

    if( !m_peelOffs || m_peelToEnd.count( aNet ) || aSpine.size() < 2 )
        return today();

    std::set<ITEM*> items;
    m_world->AllItemsInNet( aNet, items, ITEM::SOLID_T );

    // Of the pads its copper does not join to the start pad yet; a net already routed takes
    // them all (as findEndPad())
    std::set<const ITEM*> connected = connectedPads( aExcept );
    bool                  unjoined = false;

    for( ITEM* item : items )
        unjoined |= !notDestination( aExcept, item, connected );

    if( !unjoined )
        connected.clear();

    // Each pad's nearest point on the spine as drawn: how far along, how far off.  A pad behind
    // the spine's start (another pad at the source part) is no destination.
    const VECTOR2D first = VECTOR2D( aSpine[1] - aSpine[0] );
    const VECTOR2D way = first / std::max( 1.0, first.EuclideanNorm() );

    bool   found = false;
    int    rank = 0;
    double bestS = 0.0;
    double bestD = 0.0;

    for( ITEM* item : items )
    {
        if( notDestination( aExcept, item, connected ) )
            continue;

        bool skip = false;

        for( const BUNDLE_PAD& own : m_bundlePads )
            skip |= own.m_item == item;

        const VECTOR2I pos = static_cast<SOLID*>( item )->Pos();

        if( skip || VECTOR2D( pos - aSpine[0] ).Dot( way ) < 0.0 )
            continue;

        double s = 0.0;
        double along = 0.0;
        double d = std::numeric_limits<double>::max();

        for( size_t i = 0; i + 1 < aSpine.size(); i++ )
        {
            const SEG      seg( aSpine[i], aSpine[i + 1] );
            const VECTOR2I foot = seg.NearestPoint( pos );
            const double   dist = ( pos - foot ).EuclideanNorm();

            if( dist < d )
            {
                d = dist;
                s = along + ( foot - aSpine[i] ).EuclideanNorm();
            }

            along += seg.Length();
        }

        if( d > destinationReachAt( aSpine, pos ) )
            continue;

        // The first along the spine; a pad on neither layer only when there is no other, the
        // layer a tie-break (a pad on the other layer only is reached by the fans' hop)
        const int r = item->Layers().Overlaps( aLayers.m_front )                     ? 2
                      : item->Layers().Overlaps( aLayers.m_other )                   ? 1
                                                                                     : 0;

        if( found && rank > 0 && r == 0 )
            continue;

        if( !found || ( rank == 0 && r > 0 ) || s < bestS - 1.0
            || ( std::abs( s - bestS ) <= 1.0
                 && ( d < bestD
                      || ( d == bestD && ( r > rank
                                           || ( r == rank && std::tie( pos.x, pos.y )
                                                                     < std::tie( aPos.x, aPos.y ) ) ) ) ) ) )
        {
            found = true;
            rank = r;
            bestS = s;
            bestD = d;
            aPos = pos;

            if( aItem )
                *aItem = item;
        }
    }

    if( !found )
        return today();

    aBeside = true;
    return true;
}


BRAID_BUNDLE::PAD_END BRAID_PLACER::padEnd( const ITEM* aPad, int aIndex,
                                            const LAYERS& aLayers ) const
{
    BRAID_BUNDLE::PAD_END end;
    end.m_pos = static_cast<const SOLID*>( aPad )->Pos();
    end.m_net = aIndex;
    end.m_onFront = aPad->Layers().Overlaps( aLayers.m_front );
    end.m_onBack = aPad->Layers().Overlaps( aLayers.m_other );

    // On neither of the bundle's layers: a layer of the pad the bundle's vias reach, the one
    // nearest the front layer, for a via beside the pad (an LGA under a bundle on inner layers)
    if( !end.m_onFront && !end.m_onBack )
    {
        const int lo = std::max( aPad->Layers().Start(), aLayers.m_viaLayers.Start() );
        const int hi = std::min( aPad->Layers().End(), aLayers.m_viaLayers.End() );

        if( lo <= hi )
            end.m_ownLayer = std::abs( lo - aLayers.m_front ) <= std::abs( hi - aLayers.m_front ) ? lo
                                                                                                   : hi;
    }

    if( aPad->Parent() && aPad->Parent()->Type() == PCB_PAD_T )
    {
        const PAD*         pad = static_cast<const PAD*>( aPad->Parent() );
        const int          layer = end.m_onFront  ? aLayers.m_front
                                   : end.m_onBack ? aLayers.m_other
                                   : end.m_ownLayer >= 0 ? end.m_ownLayer
                                                         : aLayers.m_front;
        const PCB_LAYER_ID board = Router()->GetInterface()->GetBoardLayerFromPNSLayer( layer );

        end.m_size = pad->GetSize( board );
        // KiCad turns counterclockwise as seen, its y axis pointing down
        end.m_orient = -pad->GetOrientation().AsRadians();
        end.m_round = pad->GetShape( board ) == PAD_SHAPE::CIRCLE;
    }

    return end;
}


int BRAID_PLACER::layerCount() const
{
    return Router()->GetInterface()->GetPNSLayerFromBoardLayer( B_Cu ) + 1;
}


wxString BRAID_PLACER::LayerName( int aLayer ) const
{
    PCB_LAYER_ID layer = Router()->GetInterface()->GetBoardLayerFromPNSLayer( aLayer );

    return layer == UNDEFINED_LAYER ? wxString::Format( wxT( "layer %d" ), aLayer )
                                    : LSET::Name( layer );
}


wxString BRAID_PLACER::padText( const ITEM* aPad ) const
{
    if( !aPad || !aPad->Parent() || aPad->Parent()->Type() != PCB_PAD_T )
        return _( "a pad" );

    const PAD*       pad = static_cast<const PAD*>( aPad->Parent() );
    const FOOTPRINT* footprint = pad->GetParentFootprint();
    wxString         text = footprint ? footprint->GetReference() + wxT( " " ) : wxString();
    wxString         net = Router()->GetInterface()->GetNetName( aPad->Net() );

    if( net.IsEmpty() )
        net = pad->GetNetname();

    text += wxString::Format( _( "pad %s" ), pad->GetNumber() );

    if( !net.IsEmpty() )
        text += wxT( " (" ) + net + wxT( ")" );

    return text;
}


BRAID_PLACER::LAYERS BRAID_PLACER::workOutLayers() const
{
    LAYERS    layers;
    const int count = layerCount();

    // The front layer: one every start pad is on.  The active layer when they all reach it
    // (through-hole pads), else the first they share (SMD pads force their own layer).
    int lo = 0;
    int hi = count - 1;

    for( const BUNDLE_PAD& pad : m_bundlePads )
    {
        lo = std::max( lo, pad.m_item->Layers().Start() );
        hi = std::min( hi, pad.m_item->Layers().End() );
    }

    if( lo <= hi )
    {
        layers.m_front = ( m_layer >= lo && m_layer <= hi ) ? m_layer : lo;
    }
    else
    {
        layers.m_front = m_bundlePads.empty() ? 0 : m_bundlePads.front().m_item->Layers().Start();

        for( const BUNDLE_PAD& pad : m_bundlePads )
        {
            if( !pad.m_item->Layers().Overlaps( layers.m_front ) )
            {
                layers.m_problems.push_back(
                        wxString::Format( _( "start pad %s is not on %s" ), padText( pad.m_item ),
                                          LayerName( layers.m_front ) ) );
            }
        }
    }

    // The other layer: chosen; else the routing layer pair's partner of the front layer; else
    // the outer layer opposite it (B.Cu, or F.Cu when the front is B.Cu)
    auto usable =
            [&]( std::optional<int> aLayer )
            {
                return aLayer && *aLayer >= 0 && *aLayer < count && *aLayer != layers.m_front;
            };

    SIZES_SETTINGS pairs( m_pairSizes );

    if( usable( m_otherChosen ) )
    {
        layers.m_other = *m_otherChosen;
        layers.m_otherFrom = OTHER_FROM::CHOSEN;
    }
    else if( std::optional<int> paired = pairs.PairedLayer( layers.m_front ); usable( paired ) )
    {
        layers.m_other = *paired;
        layers.m_otherFrom = OTHER_FROM::PAIR;
    }
    else
    {
        layers.m_other = layers.m_front == count - 1 ? 0 : count - 1;
        layers.m_otherFrom = OTHER_FROM::FALLBACK;
    }

    // The vias span exactly the pair: through vias over the two outer layers, else blind (one
    // end outer) or buried, when the rules allow them; else through vias
    const int top = std::min( layers.m_front, layers.m_other );
    const int bottom = std::max( layers.m_front, layers.m_other );

    if( top == 0 && bottom == count - 1 )
    {
        layers.m_viaType = VIATYPE::THROUGH;
        layers.m_viaLayers = PNS_LAYER_RANGE( 0, count - 1 );
    }
    else
    {
        const VIATYPE    type = ( top == 0 || bottom == count - 1 ) ? VIATYPE::BLIND
                                                                    : VIATYPE::BURIED;
        const NET_HANDLE net = m_bundlePads.empty() ? nullptr : m_bundlePads.front().m_net;

        const bool allowed = Router()->GetInterface()->IsViaTypeAllowed( type, top, bottom, net );

        if( allowed && ThroughViasOnly() )
        {
            layers.m_viaType = VIATYPE::THROUGH;
            layers.m_viaLayers = PNS_LAYER_RANGE( 0, count - 1 );
            layers.m_throughOnly = true;
        }
        else if( allowed )
        {
            layers.m_viaType = type;
            layers.m_viaLayers = PNS_LAYER_RANGE( top, bottom );
        }
        else
        {
            layers.m_viaType = VIATYPE::THROUGH;
            layers.m_viaLayers = PNS_LAYER_RANGE( 0, count - 1 );
            layers.m_blindRefused = true;
        }
    }

    return layers;
}


wxString BRAID_PLACER::LayerPairText() const
{
    const LAYERS& layers = m_bundleLayers;
    wxString      text = LayerName( layers.m_front ) + wxT( " + " ) + LayerName( layers.m_other );

    switch( layers.m_viaType )
    {
    case VIATYPE::BLIND:
    case VIATYPE::BURIED:
        text += wxString::Format( layers.m_viaType == VIATYPE::BLIND ? _( ", blind vias %s-%s" )
                                                                      : _( ", buried vias %s-%s" ),
                                  LayerName( layers.m_viaLayers.Start() ),
                                  LayerName( layers.m_viaLayers.End() ) );
        break;

    default:
        text += _( ", through vias" );

        if( layers.m_blindRefused )
            text += wxT( " " ) + _( "(the board's rules forbid blind and buried vias)" );
        else if( layers.m_throughOnly && !m_throughOnlyAsked )
            text += wxT( " " ) + _( "(through vias only: the board has no blind or buried via; "
                                    "untick to allow them)" );
        else if( layers.m_throughOnly )
            text += wxT( " " ) + _( "(through vias only, as asked)" );

        break;
    }

    return text;
}


bool BRAID_PLACER::SetOtherLayer( int aLayer )
{
    if( m_idle || !IsBundle() || aLayer < 0 || aLayer >= layerCount() )
        return false;

    const LAYERS now = workOutLayers();

    if( aLayer == now.m_front || aLayer == now.m_other )
        return false;

    // Via probes are keyed by the span they ask about: the probe cache stays good
    m_otherChosen = aLayer;

    BRAID_TRACE( wxT( "other layer: %s (front %s)" ), LayerName( aLayer ),
                 LayerName( now.m_front ) );

    rebuildBranch();
    editDone();
    return true;
}


bool BRAID_PLACER::ResetOtherLayer()
{
    if( m_idle || !m_otherChosen )
        return false;

    m_otherChosen.reset();

    BRAID_TRACE( wxT( "other layer: back to the layer pair's" ) );

    rebuildBranch();
    editDone();
    return true;
}


bool BRAID_PLACER::SetThroughViasOnly( std::optional<bool> aOnly )
{
    if( aOnly == m_throughOnlyAsked )
        return false;

    m_throughOnlyAsked = aOnly;

    BRAID_TRACE( wxT( "through vias only: %s" ),
                 !aOnly ? wxT( "as the board" ) : *aOnly ? wxT( "on" ) : wxT( "off" ) );

    if( !m_idle )
        rebuildBranch();

    editDone();
    return true;
}


bool BRAID_PLACER::SetUniformPitch( bool aUniform )
{
    if( aUniform == m_uniformPitch )
        return false;

    m_uniformPitch = aUniform;

    BRAID_TRACE( wxT( "one pitch throughout: %s" ), aUniform ? wxT( "on" ) : wxT( "off" ) );

    if( !m_idle )
        rebuildBranch();

    editDone();
    return true;
}


void BRAID_PLACER::applySizes()
{
    // The rules' minimums, the largest over the bundle nets: the board's (which the board setup
    // constraints carry) and any custom rule's
    m_minWidth = m_pairSizes.BoardMinTrackWidth();
    m_minViaDiameter = 0;
    m_minViaDrill = 0;
    m_minAnnular = 0;

    const BOARD* board = nullptr;

    for( const BUNDLE_PAD& pad : m_bundlePads )
    {
        if( pad.m_item->Parent() && ( board = pad.m_item->Parent()->GetBoard() ) )
            break;
    }

    if( board )
    {
        const BOARD_DESIGN_SETTINGS& bds = board->GetDesignSettings();

        // (trial finding 17) What vias the board uses
        m_boardHasBlind = false;

        for( const PCB_TRACK* track : board->Tracks() )
        {
            if( track->Type() == PCB_VIA_T
                && static_cast<const PCB_VIA*>( track )->GetViaType() != VIATYPE::THROUGH )
            {
                m_boardHasBlind = true;
                break;
            }
        }

        m_minWidth = std::max( m_minWidth, bds.m_TrackMinWidth );
        m_minViaDiameter = bds.m_ViasMinSize;
        m_minViaDrill = bds.m_MinThroughDrill;
        m_minAnnular = bds.m_ViasMinAnnularWidth;
        m_holeClearance = bds.m_HoleToHoleMin;
    }

    // Each bundle net's class width, when the widths come from the net classes
    std::map<NET_HANDLE, int> classWidths;
    const bool                byClass = board && board->GetDesignSettings().UseNetClassTrack()
                                        && !board->GetDesignSettings().m_TempOverrideTrackWidth;

    if( RULE_RESOLVER* resolver = Router() ? Router()->GetRuleResolver() : nullptr )
    {
        std::vector<NET_HANDLE> nets;

        for( const BUNDLE_PAD& pad : m_bundlePads )
            nets.push_back( pad.m_net );

        if( nets.empty() && m_net )
            nets.push_back( m_net );

        for( NET_HANDLE net : nets )
        {
            CONSTRAINT constraint;
            SEGMENT    track;
            VIA        via;

            track.SetNet( net );
            track.SetLayer( m_layer );
            via.SetNet( net );

            auto floorOf =
                    [&]( CONSTRAINT_TYPE aType, const ITEM* aItem, int& aFloor )
                    {
                        if( resolver->QueryConstraint( aType, aItem, nullptr, m_layer, &constraint )
                            && constraint.m_Value.HasMin() )
                        {
                            aFloor = std::max( aFloor, constraint.m_Value.Min() );
                        }
                    };

            floorOf( CONSTRAINT_TYPE::CT_WIDTH, &track, m_minWidth );
            floorOf( CONSTRAINT_TYPE::CT_VIA_DIAMETER, &via, m_minViaDiameter );
            floorOf( CONSTRAINT_TYPE::CT_VIA_HOLE, &via, m_minViaDrill );

            // As the router's own sizes take a net class's width (ImportSizes)
            if( byClass
                && resolver->QueryConstraint( CONSTRAINT_TYPE::CT_WIDTH, &track, nullptr, m_layer,
                                              &constraint ) )
            {
                classWidths[net] = std::max( board->GetDesignSettings().m_TrackMinWidth,
                                             constraint.m_Value.PinnedOpt() );
            }
        }
    }

    // (trial finding 3) Nets of several classes: each is drawn at its own class's width and
    // the lanes are spaced for the widest; nets of one class all take the sizes' width
    m_netWidths.clear();

    const bool everyNet = std::all_of( m_bundlePads.begin(), m_bundlePads.end(),
                                       [&]( const BUNDLE_PAD& aPad )
                                       {
                                           return classWidths.count( aPad.m_net ) > 0;
                                       } );

    if( everyNet && !classWidths.empty() )
    {
        auto [narrowest, widest] = std::minmax_element(
                classWidths.begin(), classWidths.end(),
                []( const auto& aA, const auto& aB ) { return aA.second < aB.second; } );

        if( narrowest->second != widest->second )
            m_netWidths = classWidths;
    }

    // As asked, raised to the rules; else the sizes'
    m_width = m_widthAsked > 0 ? std::max( m_widthAsked, m_minWidth ) : m_sizesWidth;

    for( const auto& [net, width] : m_netWidths )
        m_width = m_widthAsked > 0 ? m_width : std::max( m_width, width );
    m_viaDrill = m_viaDrillAsked > 0 ? std::max( m_viaDrillAsked, m_minViaDrill )
                                     : m_sizesViaDrill;
    m_viaDiameter = m_viaDiameterAsked > 0 ? std::max( m_viaDiameterAsked, m_minViaDiameter )
                                           : m_sizesViaDiameter;

    // A via asked for keeps the least annular ring around its drill
    if( m_viaDiameterAsked > 0 || m_viaDrillAsked > 0 )
        m_viaDiameter = std::max( m_viaDiameter, m_viaDrill + 2 * m_minAnnular );

    m_rampSlope = std::clamp( m_rampSlopeAsked, MIN_RAMP_SLOPE, MAX_RAMP_SLOPE );
    m_crossingSlope = std::clamp( m_crossingSlopeAsked, MIN_CROSSING_SLOPE, MAX_CROSSING_SLOPE );
}


int BRAID_PLACER::NetTrackWidth( NET_HANDLE aNet ) const
{
    auto it = m_netWidths.find( aNet );

    return MixedWidths() && it != m_netWidths.end() ? it->second : m_width;
}


void BRAID_PLACER::rulesBetweenNets( const LAYERS& aLayers )
{
    std::vector<intptr_t> key = { aLayers.m_front, aLayers.m_other, aLayers.m_viaLayers.Start(),
                                  aLayers.m_viaLayers.End(), m_sizesClearance, m_viaDiameter,
                                  m_viaDrill };

    for( const BUNDLE_PAD& pad : m_bundlePads )
        key.push_back( reinterpret_cast<intptr_t>( pad.m_net ) );

    if( key == m_rulesKey )
        return;

    m_rulesKey = std::move( key );
    m_clearance = m_sizesClearance;
    m_viaClearance = m_sizesClearance;

    RULE_RESOLVER* resolver = Router() ? Router()->GetRuleResolver() : nullptr;

    if( !resolver )
        return;

    std::vector<NET_HANDLE> nets;

    for( const BUNDLE_PAD& pad : m_bundlePads )
    {
        if( std::find( nets.begin(), nets.end(), pad.m_net ) == nets.end() )
            nets.push_back( pad.m_net );
    }

    // QueryConstraint, not Clearance(): the latter caches temporary items by their address
    auto raise =
            [&]( const ITEM* aA, const ITEM* aB, int aLayer, int& aValue )
            {
                CONSTRAINT constraint;

                if( resolver->QueryConstraint( CONSTRAINT_TYPE::CT_CLEARANCE, aA, aB, aLayer,
                                               &constraint )
                    && constraint.m_Value.HasMin() )
                {
                    aValue = std::max( aValue, constraint.m_Value.Min() );
                }
            };

    for( size_t i = 0; i < nets.size(); i++ )
    {
        for( size_t j = 0; j < nets.size(); j++ )
        {
            if( i == j )
                continue;

            VIA via( VECTOR2I(), aLayers.m_viaLayers, m_viaDiameter, m_viaDrill, nets[i],
                     aLayers.m_viaType );
            VIA other( VECTOR2I(), aLayers.m_viaLayers, m_viaDiameter, m_viaDrill, nets[j],
                       aLayers.m_viaType );

            for( int layer : { aLayers.m_front, aLayers.m_other } )
            {
                SEGMENT a( SEG( VECTOR2I(), VECTOR2I() ), nets[i] );
                SEGMENT b( SEG( VECTOR2I(), VECTOR2I() ), nets[j] );

                a.SetLayer( layer );
                a.SetWidth( m_width );
                b.SetLayer( layer );
                b.SetWidth( m_width );

                if( i < j )
                {
                    raise( &a, &b, layer, m_clearance );
                    raise( &via, &other, layer, m_viaClearance );
                }

                raise( &via, &b, layer, m_viaClearance );
            }
        }
    }

    BRAID_TRACE( wxT( "clearances between the bundle nets: tracks %d, vias %d (sizes' %d)" ),
                 m_clearance, m_viaClearance, m_sizesClearance );
}


wxString BRAID_PLACER::LengthIn( EDA_UNITS aUnits, double aIU, int aMmDigits )
{
    const double mm = aIU / 1e6;

    switch( aUnits )
    {
    case EDA_UNITS::MILS:
        return wxString::FromCDouble( mm / 0.0254, std::max( 0, aMmDigits - 2 ) ) + wxT( " " )
               + EDA_UNIT_UTILS::GetLabel( EDA_UNITS::MILS );

    case EDA_UNITS::INCH:
        return wxString::FromCDouble( mm / 25.4, aMmDigits + 1 ) + wxT( " " )
               + EDA_UNIT_UTILS::GetLabel( EDA_UNITS::INCH );

    case EDA_UNITS::UM:
        return wxString::FromCDouble( mm * 1000.0, std::max( 0, aMmDigits - 3 ) ) + wxT( " " )
               + EDA_UNIT_UTILS::GetLabel( EDA_UNITS::UM );

    case EDA_UNITS::CM:
        return wxString::FromCDouble( mm / 10.0, aMmDigits + 1 ) + wxT( " " )
               + EDA_UNIT_UTILS::GetLabel( EDA_UNITS::CM );

    default:
        return wxString::FromCDouble( mm, aMmDigits ) + wxT( " mm" );
    }
}


wxString BRAID_PLACER::LengthText( double aIU, int aMmDigits ) const
{
    return m_lengthText ? m_lengthText( aIU, aMmDigits )
                        : LengthIn( EDA_UNITS::MM, aIU, aMmDigits );
}


wxString BRAID_PLACER::sizesText() const
{
    auto mm =
            [this]( int aIU )
            {
                return LengthText( aIU, 3 );
            };

    wxString text = wxString::Format( _( "tracks %s" ), mm( m_width ) );

    if( MixedWidths() )
    {
        int narrowest = m_width;

        for( const auto& [net, width] : m_netWidths )
            narrowest = std::min( narrowest, width );

        text = wxString::Format( _( "tracks %s to %s (each net its class's; spaced for the "
                                    "widest)" ),
                                 mm( narrowest ), mm( m_width ) );
    }
    else if( m_widthAsked > 0 && m_width != m_widthAsked )
        text += wxT( " " ) + wxString::Format( _( "(%s asked: the rules' minimum is %s)" ),
                                               mm( m_widthAsked ), mm( m_minWidth ) );
    else if( m_widthAsked == 0 )
        text += wxT( " " ) + _( "(the net class's)" );
    else if( !m_netWidths.empty() )
        text += wxT( " " ) + _( "(asked: every net, though their classes differ)" );

    text += wxT( "; " ) + wxString::Format( _( "vias %s / %s" ), mm( m_viaDiameter ),
                                            mm( m_viaDrill ) );

    if( m_viaDrillAsked > 0 && m_viaDrill != m_viaDrillAsked )
        text += wxT( " " ) + wxString::Format( _( "(drill %s asked: the rules' minimum is "
                                                  "%s)" ),
                                               mm( m_viaDrillAsked ), mm( m_minViaDrill ) );

    if( m_viaDiameterAsked > 0 && m_viaDiameter != m_viaDiameterAsked )
        text += wxT( " " ) + wxString::Format( _( "(size %s asked: the rules' minimum is %s, "
                                                  "the drill plus a %s ring)" ),
                                               mm( m_viaDiameterAsked ),
                                               mm( m_minViaDiameter ), mm( m_minAnnular ) );

    if( m_rampSlope != 1.0 || m_rampSlopeAsked != m_rampSlope )
    {
        text += wxT( "; " ) + wxString::Format( _( "spreads at %.0f degrees" ),
                                                std::atan( m_rampSlope ) * 180.0 / M_PI );

        if( m_rampSlopeAsked != m_rampSlope )
            text += wxT( " " ) + _( "(clamped)" );
    }

    return text;
}


bool BRAID_PLACER::SetTrackWidth( int aWidth )
{
    aWidth = std::max( aWidth, 0 );

    if( aWidth == m_widthAsked )
        return false;

    m_widthAsked = aWidth;
    applySizes();

    BRAID_TRACE( wxT( "track width: %d asked, %d used (rules' minimum %d, sizes' %d)" ), aWidth,
                 m_width, m_minWidth, m_sizesWidth );

    if( !m_idle )
        rebuildBranch();

    editDone();
    return true;
}


bool BRAID_PLACER::SetViaDiameter( int aDiameter )
{
    aDiameter = std::max( aDiameter, 0 );

    if( aDiameter == m_viaDiameterAsked )
        return false;

    m_viaDiameterAsked = aDiameter;
    applySizes();

    BRAID_TRACE( wxT( "via diameter: %d asked, %d used (rules' minimum %d, ring %d, sizes' %d)" ),
                 aDiameter, m_viaDiameter, m_minViaDiameter, m_minAnnular, m_sizesViaDiameter );

    if( !m_idle )
        rebuildBranch();

    editDone();
    return true;
}


bool BRAID_PLACER::SetViaDrill( int aDrill )
{
    aDrill = std::max( aDrill, 0 );

    if( aDrill == m_viaDrillAsked )
        return false;

    m_viaDrillAsked = aDrill;
    applySizes();

    BRAID_TRACE( wxT( "via drill: %d asked, %d used (rules' minimum %d, sizes' %d); diameter %d" ),
                 aDrill, m_viaDrill, m_minViaDrill, m_sizesViaDrill, m_viaDiameter );

    if( !m_idle )
        rebuildBranch();

    editDone();
    return true;
}


bool BRAID_PLACER::SetRampSlope( double aSlope )
{
    if( !( aSlope > 0.0 ) || aSlope == m_rampSlopeAsked )
        return false;

    m_rampSlopeAsked = aSlope;
    applySizes();

    BRAID_TRACE( wxT( "ramp slope: %.3f asked, %.3f used" ), aSlope, m_rampSlope );

    if( !m_idle )
        rebuildBranch();

    editDone();
    return true;
}


/// Every number of the fans' shape the same.
static bool sameFan( const BRAID_FAN_PARAMS& aA, const BRAID_FAN_PARAMS& aB )
{
    return aA.m_style == aB.m_style && aA.m_minRadius == aB.m_minRadius
           && aA.m_maxAngle == aB.m_maxAngle && aA.m_arcStep == aB.m_arcStep
           && aA.m_handle == aB.m_handle && aA.m_delta == aB.m_delta
           && aA.m_deltaStagger == aB.m_deltaStagger && aA.m_spacingMargin == aB.m_spacingMargin
           && aA.m_padRun == aB.m_padRun && aA.m_cornerRadii == aB.m_cornerRadii
           && aA.m_sharpFallback == aB.m_sharpFallback && aA.m_walk == aB.m_walk
           && aA.m_viaFan == aB.m_viaFan && aA.m_viaFanRows == aB.m_viaFanRows
           && aA.m_viaFanShifts == aB.m_viaFanShifts && aA.m_viaFanMargin == aB.m_viaFanMargin
           && aA.m_viaFanCandidates == aB.m_viaFanCandidates
           && aA.m_escapeSpots == aB.m_escapeSpots && aA.m_viaInPad == aB.m_viaInPad
           && aA.m_facingRows == aB.m_facingRows && aA.m_arcs == aB.m_arcs;
}


void BRAID_PLACER::SetFanParams( const BRAID_FAN_PARAMS& aParams )
{
    setFan( aParams, wxT( "fan params" ) );
}


bool BRAID_PLACER::setFan( const BRAID_FAN_PARAMS& aFan, const wxString& aWhat )
{
    if( sameFan( aFan, m_fanParams ) )
        return false;

    m_fanParams = aFan;

    BRAID_TRACE( wxT( "fan: %s; style %s, least radius %d, stagger %.2f, handle %.3f, pad run %d" ),
                 aWhat,
                 aFan.m_style == BRAID_FAN_PARAMS::STYLE::CURVED ? wxT( "curved" )
                                                                 : wxT( "45 degrees" ),
                 aFan.m_minRadius, aFan.m_deltaStagger, aFan.m_handle, aFan.m_padRun );

    if( !m_idle )
        rebuildBranch();

    editDone();
    return true;
}


bool BRAID_PLACER::SetFanStyle( BRAID_FAN_PARAMS::STYLE aStyle )
{
    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_style = aStyle;
    return setFan( fan, wxT( "style" ) );
}


bool BRAID_PLACER::SetFanMinRadius( int aRadius )
{
    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_minRadius = aRadius > 0 ? aRadius : -1;
    return setFan( fan, wxT( "least radius" ) );
}


bool BRAID_PLACER::SetFanStagger( double aStagger )
{
    if( !std::isfinite( aStagger ) )
        return false;

    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_deltaStagger = std::clamp( aStagger, 0.0, MAX_FAN_STAGGER );
    return setFan( fan, wxT( "stagger" ) );
}


bool BRAID_PLACER::SetFanHandle( double aHandle )
{
    if( !std::isfinite( aHandle ) )
        return false;

    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_handle = std::clamp( aHandle, MIN_FAN_HANDLE, MAX_FAN_HANDLE );
    return setFan( fan, wxT( "handle" ) );
}


bool BRAID_PLACER::SetFanPadRun( int aRun )
{
    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_padRun = std::max( aRun, 0 );
    return setFan( fan, wxT( "pad run" ) );
}


bool BRAID_PLACER::SetViaFan( bool aOn )
{
    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_viaFan = aOn;
    return setFan( fan, aOn ? wxT( "via fan on" ) : wxT( "via fan off" ) );
}


bool BRAID_PLACER::SetViaFanRows( int aRows )
{
    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_viaFanRows = std::clamp( aRows, 1, MAX_VIA_FAN_ROWS );
    return setFan( fan, wxString::Format( wxT( "via fan rows %d" ), fan.m_viaFanRows ) );
}


bool BRAID_PLACER::SetViaFanShifts( int aShifts )
{
    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_viaFanShifts = std::clamp( aShifts, 0, MAX_VIA_FAN_SHIFTS );
    return setFan( fan, wxString::Format( wxT( "via fan shifts %d" ), fan.m_viaFanShifts ) );
}


bool BRAID_PLACER::SetViaFanMargin( int aMargin )
{
    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_viaFanMargin = std::max( aMargin, 0 );
    return setFan( fan, wxString::Format( wxT( "via fan margin %d" ), fan.m_viaFanMargin ) );
}


bool BRAID_PLACER::SetViaFanCandidates( int aCandidates )
{
    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_viaFanCandidates = std::clamp( aCandidates, 1, MAX_VIA_FAN_CANDIDATES );
    return setFan( fan, wxString::Format( wxT( "via fan candidates %d" ),
                                          fan.m_viaFanCandidates ) );
}


bool BRAID_PLACER::SetEscapeSpots( int aSpots )
{
    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_escapeSpots = std::clamp( aSpots, 0, MAX_ESCAPE_SPOTS );
    return setFan( fan, wxString::Format( wxT( "escape spots %d" ), fan.m_escapeSpots ) );
}


bool BRAID_PLACER::SetViaInPad( bool aOn )
{
    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_viaInPad = aOn;
    return setFan( fan, aOn ? wxT( "via in pad allowed" ) : wxT( "no via in pad" ) );
}


bool BRAID_PLACER::SetFacingRows( bool aOn )
{
    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_facingRows = aOn;
    return setFan( fan, aOn ? wxT( "facing rows on" ) : wxT( "facing rows off" ) );
}


bool BRAID_PLACER::SetArcs( bool aOn )
{
    BRAID_FAN_PARAMS fan = m_fanParams;
    fan.m_arcs = aOn;
    return setFan( fan, aOn ? wxT( "arcs" ) : wxT( "chords" ) );
}


int BRAID_PLACER::FanMinRadius() const
{
    // As BRAID_FAN::MinRadius(): the body's innermost lane turns on one track pitch
    if( m_fanParams.m_minRadius < 0 )
        return std::max( 1, m_width + m_clearance );

    return std::max( 1, m_fanParams.m_minRadius );
}


bool BRAID_PLACER::SetMinBendRadius( int aRadius )
{
    aRadius = std::max( aRadius, 0 );

    if( aRadius == m_minBendRadius )
        return false;

    m_minBendRadius = aRadius;

    BRAID_TRACE( wxT( "least bend radius: %d asked (the bundle's own %d)" ), aRadius,
                 OwnBendRadius() );

    if( !m_idle )
        rebuildBranch();

    editDone();
    return true;
}


int BRAID_PLACER::OwnBendRadius() const
{
    if( !m_bundle )
        return 0;

    return KiROUND( m_bundle->HalfWidth() + m_bundle->Pitch() );
}


bool BRAID_PLACER::SetCrossingSlope( double aSlope )
{
    if( !( aSlope > 0.0 ) || !std::isfinite( aSlope ) || aSlope == m_crossingSlopeAsked )
        return false;

    m_crossingSlopeAsked = aSlope;
    applySizes();

    BRAID_TRACE( wxT( "crossing slope: %.3f asked, %.3f used" ), aSlope, m_crossingSlope );

    if( !m_idle )
        rebuildBranch();

    editDone();
    return true;
}


bool BRAID_PLACER::SetCrossingLead( int aLead )
{
    aLead = std::max( aLead, 0 );

    if( aLead == m_crossingLead )
        return false;

    m_crossingLead = aLead;

    BRAID_TRACE( wxT( "crossing lead: %d" ), aLead );

    if( !m_idle )
        rebuildBranch();

    editDone();
    return true;
}


bool BRAID_PLACER::SetLaneGap( int aGap )
{
    aGap = std::max( aGap, 0 );

    if( aGap == m_laneGap )
        return false;

    m_laneGap = aGap;

    if( !m_idle )
        rebuildBranch();

    editDone();
    return true;
}


bool BRAID_PLACER::CycleOtherLayer( int aStep )
{
    if( m_idle || !IsBundle() )
        return false;

    const int    count = layerCount();
    const LAYERS now = workOutLayers();
    int          layer = now.m_other;

    if( count < 2 )
        return false;

    do
    {
        layer = ( layer + ( aStep < 0 ? count - 1 : 1 ) ) % count;
    } while( layer == now.m_front );

    return SetOtherLayer( layer );
}


const std::vector<BRAID_PLACER::COLLISION>& BRAID_PLACER::CollisionList() const
{
    if( !m_collisionsCounted )
    {
        using CLOCK = std::chrono::steady_clock;

        CLOCK::time_point t0 = CLOCK::now();
        countCollisions();
        m_collisionMs = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();
        m_collisionsCounted = true;
    }

    return m_collisions;
}


int BRAID_PLACER::BodyCollisions() const
{
    int count = 0;

    for( const COLLISION& collision : CollisionList() )
    {
        if( collision.m_body )
            count++;
    }

    return count;
}


wxString BRAID_PLACER::PairText() const
{
    if( !m_bundle || m_pairs.empty() )
        return wxEmptyString;

    auto lengthOf =
            []( const BRAID_BUNDLE::RUN* aRun )
            {
                double length = 0.0;

                for( const BRAID_BUNDLE::PIECE& piece : aRun->m_pieces )
                {
                    if( piece.m_kind == BRAID_BUNDLE::PIECE_KIND::TRACK )
                        length += piece.m_line.Length();
                }

                return length;
            };

    auto hops =
            []( const BRAID_BUNDLE::RUN* aRun )
            {
                return ( aRun->m_startFan == BRAID_BUNDLE::FAN_HOW::HOP )
                       + 2 * ( aRun->m_endFan == BRAID_BUNDLE::FAN_HOW::HOP );
            };

    wxString text;

    for( const auto& [p, n] : m_pairs )
    {
        const BRAID_BUNDLE::RUN* runP = m_bundle->RunOf( p );
        const BRAID_BUNDLE::RUN* runN = m_bundle->RunOf( n );

        if( !runP || !runN )
            continue;

        wxString name = NetName( p );

        // The pair's name: its P net's without the polarity
        for( const wxString& suffix : { wxT( "_P" ), wxT( "+" ), wxT( "P" ) } )
        {
            if( name.EndsWith( suffix ) )
            {
                name = name.Left( name.Length() - suffix.Length() );
                break;
            }
        }

        bool kept = false;

        for( const auto& [kp, kn] : m_bundle->Plan()->PairsKept() )
            kept |= ( kp == p && kn == n ) || ( kp == n && kn == p );

        if( !text.IsEmpty() )
            text += wxT( "; " );

        const bool leftOut = runP->m_startFan == BRAID_BUNDLE::FAN_HOW::NONE
                             || runP->m_endFan == BRAID_BUNDLE::FAN_HOW::NONE
                             || runN->m_startFan == BRAID_BUNDLE::FAN_HOW::NONE
                             || runN->m_endFan == BRAID_BUNDLE::FAN_HOW::NONE;

        if( leftOut )
        {
            using HOW = BRAID_BUNDLE::FAN_HOW;

            // (trial 2, finding 5) Out together at an end: the pair is out, not half of it
            const bool startOut = runP->m_startFan == HOW::NONE && runN->m_startFan == HOW::NONE;
            const bool endOut = runP->m_endFan == HOW::NONE && runN->m_endFan == HOW::NONE;
            const bool half = ( ( runP->m_startFan == HOW::NONE ) != ( runN->m_startFan == HOW::NONE ) )
                              || ( ( runP->m_endFan == HOW::NONE ) != ( runN->m_endFan == HOW::NONE ) );

            if( half )
                text += wxString::Format( _( "%s: one net left out, the pair split" ), name );
            else
                text += wxString::Format( _( "%s: the pair is out at %s (both nets left out)" ),
                                          name, startOut && endOut ? _( "both ends" )
                                                : startOut         ? _( "the start" )
                                                                   : _( "the end" ) );

            continue;
        }

        text += wxString::Format( _( "%s skew %s" ), name,
                                  LengthText( std::abs( lengthOf( runP ) - lengthOf( runN ) ),
                                              2 ) );

        if( !kept )
            text += wxT( " " ) + _( "(planned apart: not side by side at both ends)" );
        else if( hops( runP ) != hops( runN ) )
            text += wxT( " " ) + _( "(split by a hop at an end)" );
    }

    if( m_pairGap > 0 && m_pairGap < m_clearance && m_laneGap == 0 )
    {
        text += wxString::Format( _( "; lanes %s apart, wider than the pairs' %s gap "
                                     "(the clearance)" ),
                                  LengthText( m_clearance, 3 ), LengthText( m_pairGap, 3 ) );
    }

    return text;
}


std::vector<std::pair<wxString, wxString>> BRAID_PLACER::Status( bool aCountCollisions ) const
{
    std::vector<std::pair<wxString, wxString>> lines;

    if( !IsBundle() )
        return lines;

    if( !m_bundle )
    {
        lines.emplace_back( _( "Braid" ), _( "no bundle: no other pads to reach" ) );
        return lines;
    }

    // First, so it cannot be missed: how many of the nets asked for this bundle connects
    lines.emplace_back( _( "Connected" ),
                        wxString::Format( _( "%d of %d nets connected" ), ConnectedNets(),
                                          (int) m_bundlePads.size() ) );

    if( IsEditing() )
    {
#ifdef __WXMAC__
        lines.emplace_back( _( "Editing" ),
                            _( "drag points (drag the bundle to add one), drag crossings, drag a "
                               "dive via onto another crossing, drag a diamond along the spine to move where a "
                               "net leaves (to the end to keep it in); double-click a point to remove "
                               "it; V on the bundle changes layer there (drag its pill, "
                               "double-click it away); +/- or a layer key picks the other "
                               "layer; Cmd+Z undo, "
                               "Shift+Cmd+Z redo; Enter accepts, Esc cancels" ) );
#else
        lines.emplace_back( _( "Editing" ),
                            _( "drag points (drag the bundle to add one), drag crossings, drag a "
                               "dive via onto another crossing, drag a diamond along the spine to move where a "
                               "net leaves (to the end to keep it in); double-click a point to remove "
                               "it; V on the bundle changes layer there (drag its pill, "
                               "double-click it away); +/- or a layer key picks the other "
                               "layer; Ctrl+Z undo, "
                               "Ctrl+Y redo; Enter accepts, Esc cancels" ) );
#endif
    }

    wxString bundle = wxString::Format( _( "%d nets, %d vias" ), (int) m_bundle->Runs().size(),
                                        m_bundle->ViaCount() );

    if( m_bundle->Windows().size() == 1 )
        bundle += _( ", 1 stage" );
    else if( !m_bundle->Windows().empty() )
        bundle += wxString::Format( _( ", %d stages" ), (int) m_bundle->Windows().size() );

    if( m_bundle->Underpasses().size() == 1 )
        bundle += _( ", 1 underpass" );
    else if( !m_bundle->Underpasses().empty() )
        bundle += wxString::Format( _( ", %d underpasses" ), (int) m_bundle->Underpasses().size() );

    if( m_bundle->Deflections().size() == 1 )
        bundle += _( ", 1 detour" );
    else if( !m_bundle->Deflections().empty() )
        bundle += wxString::Format( _( ", %d detours" ), (int) m_bundle->Deflections().size() );

    lines.emplace_back( _( "Braid" ), bundle );

    // Lane spacing: the gap where no via is near, and the vias' pitch where the lanes spread
    wxString spacing = wxString::Format( _( "lane gap %s" ), LengthText( m_bundle->LaneGap(), 3 ) );

    if( m_bundle->LaneGapRaised() )
        spacing += wxT( " " ) + wxString::Format( _( "(%s asked: below the clearance)" ),
                                                  LengthText( m_laneGap, 3 ) );

    if( m_bundle->UniformFallback() )
        spacing += wxT( "; " ) + _( "one pitch throughout (shown: the spreads did not settle, "
                                    "and this has fewer problems)" );
    else if( m_bundle->UniformPitch() )
        spacing += wxT( "; " ) + _( "one pitch throughout" );
    else if( !m_bundle->Spreads().empty() )
        spacing += wxT( "; " ) + wxString::Format( _( "spread to %s at the vias" ),
                                                   LengthText( m_bundle->Pitch(), 3 ) );

    // The bends, and the crossings when not as short as they go
    if( m_minBendRadius > 0 )
    {
        const int own = OwnBendRadius();

        if( m_minBendRadius > own )
            spacing += wxT( "; " ) + wxString::Format( _( "bends at least %s" ),
                                                       LengthText( m_minBendRadius, 3 ) );
        else
            spacing += wxT( "; " ) + wxString::Format( _( "bends %s (%s asked: the "
                                                          "bundle's own is the least)" ),
                                                       LengthText( own, 3 ),
                                                       LengthText( m_minBendRadius, 3 ) );
    }

    if( m_crossingSlope != MAX_CROSSING_SLOPE || m_crossingSlopeAsked != m_crossingSlope )
    {
        spacing += wxT( "; " ) + wxString::Format( _( "crossings %.1f times the shortest" ),
                                                   MAX_CROSSING_SLOPE / m_crossingSlope );

        if( m_crossingSlopeAsked != m_crossingSlope )
            spacing += wxT( " " ) + _( "(clamped)" );
    }

    // The spine had no room for the crossings as gentle as asked: they were made steeper
    if( m_bundle->CrossingSteepened() && !m_bundle->Windows().empty() )
    {
        spacing += wxT( "; " ) + wxString::Format( _( "crossings steepened to %.1f times the "
                                                      "shortest to fit the spine" ),
                                                   MAX_CROSSING_SLOPE
                                                           / m_bundle->CrossingSlopeUsed() );
    }

    if( m_crossingLead > 0 )
    {
        spacing += wxT( "; " )
                   + wxString::Format( _( "%s lead at the stage vias" ),
                                       LengthText( m_crossingLead, 3 ) );
    }

    lines.emplace_back( _( "Spacing" ), spacing );
    lines.emplace_back( _( "Sizes" ), sizesText() );

    wxString layers = LayerPairText();

    switch( m_bundleLayers.m_otherFrom )
    {
    case OTHER_FROM::CHOSEN:   layers += wxT( "; " ) + _( "other layer chosen" ); break;
    case OTHER_FROM::PAIR:     layers += wxT( "; " ) + _( "other layer from the layer pair" ); break;
    case OTHER_FROM::FALLBACK:
        layers += wxT( "; " ) + wxString::Format( _( "the layer pair gives no partner for %s: "
                                                     "the opposite outer layer" ),
                                                  LayerName( m_bundleLayers.m_front ) );
        break;
    }

    lines.emplace_back( _( "Layers" ), layers );

    wxString plan = PlanText();

    if( HandMadeGroupsDropped() )
        plan += wxT( "; " ) + _( "automatic groups: the hand-made ones do not fit the net order "
                                 "this spine gives (they come back when it does)" );
    else if( UsesHandMadeGroups() )
        plan += wxT( "; " ) + _( "hand-made groups" );

    lines.emplace_back( _( "Plan" ), plan );

    // Where every net goes, and what the spine does not reach
    lines.emplace_back( _( "Destinations" ), DestinationText() );

    // Peel-offs: who leaves where, to which pad
    if( m_bundle->PeelsOff() )
        lines.emplace_back( _( "Exits" ), ExitText() );

    // Cheaper ways in, only when there is one
    for( std::pair<wxString, wxString>& hint : HintText() )
        lines.push_back( std::move( hint ) );

    // A regroup in hand: what dropping it here does, and what it costs, in plain words
    if( IsRegrouping() && m_regroupChosen >= 0 )
    {
        const REGROUP_OPTION& chosen = m_regroupOptions[m_regroupChosen];
        const int             base = m_regroupOptions.front().m_vias;
        wxString              netName = Router()->GetInterface()->GetNetName( m_regroupNet );
        wxString              text = RegroupWords( m_regroupChosen );

        if( netName.IsEmpty() )
            netName = wxString::Format( wxT( "#%d" ), RegroupNetIndex() );

        if( chosen.m_regroup.m_kind != BRAID_PLAN::REGROUP_KIND::CURRENT )
            text += wxString::Format( _( ", %d vias -> %d" ), base, chosen.m_vias );

        if( m_regroupHover >= 0 && !m_regroupOptions[m_regroupHover].m_available )
        {
            text += wxT( "; " ) + wxString::Format( _( "cannot %s here: %s" ),
                                                    RegroupWords( m_regroupHover ),
                                                    m_regroupOptions[m_regroupHover].m_why );
        }

        lines.emplace_back( wxString::Format( _( "Regroup %s" ), netName ), text );
    }

    // Problems in words, one phrase per kind
    std::map<BRAID_BUNDLE::PROBLEM_KIND, int> kinds;

    for( const BRAID_BUNDLE::PROBLEM& problem : m_bundle->Problems() )
        kinds[problem.m_kind]++;

    wxString problems;

    // Pads the front layer does not reach, by name: no via is guessed for them
    for( const wxString& problem : m_bundleLayers.m_problems )
        problems += ( problems.IsEmpty() ? wxString() : wxString( wxT( ", " ) ) ) + problem;

    for( const auto& [kind, count] : kinds )
    {
        wxString phrase;

        switch( kind )
        {
        case BRAID_BUNDLE::PROBLEM_KIND::BLOCKED_BOTH:
            phrase = count == 1 ? _( "blocked on both layers at 1 place" )
                                : wxString::Format( _( "blocked on both layers at %d places" ),
                                                    count );
            break;

        case BRAID_BUNDLE::PROBLEM_KIND::SQUEEZED:
            phrase = _( "stages squeezed" );
            break;

        case BRAID_BUNDLE::PROBLEM_KIND::CORNER:
            phrase = count == 1 ? _( "a turn too tight for the bundle, cut" )
                                : wxString::Format( _( "%d turns too tight for the bundle, cut" ),
                                                    count );
            break;

        case BRAID_BUNDLE::PROBLEM_KIND::OVERRUN:
            phrase = _( "the stages need more spine: the body runs past its end" );
            break;

        case BRAID_BUNDLE::PROBLEM_KIND::NO_VIA_SPOT:
            phrase = count == 1 ? _( "no via spot for an underpass" )
                                : wxString::Format( _( "no via spot for %d underpasses" ), count );
            break;

        case BRAID_BUNDLE::PROBLEM_KIND::FAN_ROOM:
            phrase = _( "the spine ends too close to the pads for a clean fan" );
            break;

        case BRAID_BUNDLE::PROBLEM_KIND::UNSETTLED:
            phrase = count == 1 ? _( "the lanes did not spread at 1 via spot (one pitch "
                                     "throughout did worse)" )
                                : wxString::Format( _( "the lanes did not spread at %d via spots "
                                                       "(one pitch throughout did worse)" ),
                                                    count );
            break;
        }

        problems += ( problems.IsEmpty() ? wxString() : wxString( wxT( ", " ) ) ) + phrase;
    }

    // The exits' problems, each in a sentence of its own
    for( const auto& [at, text] : ExitProblemText() )
        problems += ( problems.IsEmpty() ? wxString() : wxString( wxT( "; " ) ) ) + text;

    lines.emplace_back( _( "Problems" ), problems.IsEmpty() ? _( "none" ) : problems );

    // (hero finding 1) The stage nudges: where each landed, and what stopped one short
    if( !m_bundle->NudgeNotes().empty() )
    {
        wxString nudges;

        for( const BRAID_BUNDLE::NUDGE_NOTE& note : m_bundle->NudgeNotes() )
        {
            wxString text;

            if( note.m_stop == BRAID_BUNDLE::NUDGE_STOP::NONE )
                text = wxString::Format( _( "stage %d moved %s as asked" ), note.m_stage + 1,
                                         LengthText( note.m_got, 1 ) );
            else
                text = wxString::Format( _( "stage %d moved %s (%s asked); in the way: %s" ),
                                         note.m_stage + 1, LengthText( note.m_got, 1 ),
                                         LengthText( note.m_asked, 1 ),
                                         wxString::FromUTF8( BRAID_BUNDLE::NudgeStopWords(
                                                 note.m_stop ) ) );

            if( note.m_squeezed )
                text += wxT( " " ) + _( "(it stands on what is blocked)" );

            nudges += ( nudges.IsEmpty() ? wxString() : wxString( wxT( "; " ) ) ) + text;
        }

        lines.emplace_back( _( "Nudges" ), nudges );
    }

    // The fans: how they reached the pads, and who was left out (the user decides)
    {
        wxString fans;

        auto add =
                [&]( const wxString& aPhrase )
                {
                    fans += ( fans.IsEmpty() ? wxString() : wxString( wxT( ", " ) ) ) + aPhrase;
                };

        const double trim = std::max( m_bundle->TrimStart(), m_bundle->TrimEnd() );

        if( trim > 0.0 )
        {
            add( wxString::Format( _( "body cut back %s / %s from the spine's ends for room" ),
                                   LengthText( m_bundle->TrimStart(), 1 ),
                                   LengthText( m_bundle->TrimEnd(), 1 ) ) );
        }

        if( m_bundle->FanHops() == 1 )
            add( wxString::Format( _( "1 hops through %s by a via" ),
                                   LayerName( m_bundleLayers.m_other ) ) );
        else if( m_bundle->FanHops() > 0 )
            add( wxString::Format( _( "%d hop through %s by a via each" ), m_bundle->FanHops(),
                                   LayerName( m_bundleLayers.m_other ) ) );

        if( m_bundle->FanWalks() > 0 )
            add( wxString::Format( _( "%d walked around copper" ), m_bundle->FanWalks() ) );

        if( m_bundle->ViasSaved() == 1 )
            add( wxString::Format( _( "1 stays on %s to the pad (a via saved)" ),
                                   LayerName( m_bundleLayers.m_other ) ) );
        else if( m_bundle->ViasSaved() > 0 )
            add( wxString::Format( _( "%d stay on %s to the pad (a via saved each)" ),
                                   m_bundle->ViasSaved(), LayerName( m_bundleLayers.m_other ) ) );

        if( m_bundleLayers.m_otherLayerPads.size() == 1 )
            add( wxString::Format( _( "1 end pad on %s only, reached by a via" ),
                                   LayerName( m_bundleLayers.m_other ) ) );
        else if( !m_bundleLayers.m_otherLayerPads.empty() )
            add( wxString::Format( _( "%d end pads on %s only, reached by a via" ),
                                   (int) m_bundleLayers.m_otherLayerPads.size(),
                                   LayerName( m_bundleLayers.m_other ) ) );

        if( !m_bundleLayers.m_ownLayerPads.empty() )
            add( wxString::Format( _( "%d end pads on neither layer, reached by a via beside each" ),
                                   (int) m_bundleLayers.m_ownLayerPads.size() ) );

        if( m_bundle->Direct() )
            add( _( "facing rows: no body, every net one curve from pad to pad" ) );

        if( m_bundle->LayerChange() )
            add( wxString::Format( _( "the bundle changes to %s at %s" ),
                                   LayerName( m_bundleLayers.m_other ),
                                   LengthText( *m_bundle->LayerChange(), 1 ) ) );
        else if( m_layerChange )
            add( _( "the layer change asked for has no room on the body" ) );

        if( m_bundle->ViaFanVias() > 0 && m_bundle->ViaFanRows() > 1 )
            add( wxString::Format( _( "%d vias near the pads, staggered in %d rows" ),
                                   m_bundle->ViaFanVias(), m_bundle->ViaFanRows() ) );
        else if( m_bundle->ViaFanVias() > 0 )
            add( wxString::Format( _( "%d vias near the pads" ), m_bundle->ViaFanVias() ) );

        const std::vector<wxString> gaps = FanGapText();

        for( const wxString& gap : gaps )
            add( gap );

        if( gaps.empty() )
            fans = fans.IsEmpty() ? _( "every pad reached" ) : _( "every pad reached; " ) + fans;

        if( m_fanParams.m_style == BRAID_FAN_PARAMS::STYLE::STAIRCASE )
            fans += wxT( "; " ) + _( "45 degree fans" );

        lines.emplace_back( _( "Fanout" ), fans );

        // (trial finding 15) What a fan tried before leaving a net out: a curved fan's last
        // resort is every 45 degree shape, so the fans' settings cannot bring such a net in
        wxString tried;

        if( m_fanParams.m_style == BRAID_FAN_PARAMS::STYLE::CURVED && m_fanParams.m_sharpFallback )
            tried = _( "; every fan shape was tried (curved, 45 degree, by a via, walked): the "
                       "fan settings will not bring it in, the spine's ends or the pads' way out "
                       "may" );
        else if( m_fanParams.m_style == BRAID_FAN_PARAMS::STYLE::STAIRCASE )
            tried = _( "; 45 degree shapes, vias and walks tried: curved fans may yet" );

        // (trial 2, finding 2) A net can be left out at both its ends: the nets are counted
        // as nets, and the ends beside them when there are more
        std::set<int> outNets;

        for( const BRAID_BUNDLE::FAN_GAP& gap : m_bundle->FanGaps() )
            outNets.insert( gap.m_net );

        const int nets = (int) outNets.size();
        const int ends = (int) gaps.size();

        if( nets == 1 && ends == 1 )
        {
            lines.emplace_back( _( "Left out" ), _( "1 net stops where its copper ends (marked); "
                                                    "accepting leaves it as ratsnest" ) + tried );
        }
        else if( nets == 1 )
        {
            lines.emplace_back( _( "Left out" ),
                                wxString::Format( _( "1 net stops where its copper ends, at %d "
                                                     "ends (marked); accepting leaves it as "
                                                     "ratsnest" ),
                                                  ends ) + tried );
        }
        else if( nets == ends && nets > 0 )
        {
            lines.emplace_back( _( "Left out" ),
                                wxString::Format( _( "%d nets stop where their copper ends "
                                                     "(marked); accepting leaves them as "
                                                     "ratsnest" ),
                                                  nets ) + tried );
        }
        else if( nets > 1 )
        {
            lines.emplace_back( _( "Left out" ),
                                wxString::Format( _( "%d nets stop where their copper ends, at %d "
                                                     "ends (marked); accepting leaves them as "
                                                     "ratsnest" ),
                                                  nets, ends ) + tried );
        }
    }

    // (trial 2, finding 4) Facing rows that did not go pad to pad, and why
    if( m_bundle && !m_bundle->Direct()
        && m_bundle->DirectWhy().m_kind != BRAID_BUNDLE::DIRECT_REFUSAL::NONE )
    {
        lines.emplace_back( _( "Facing rows" ), DirectWhyText() );
    }

    // Differential pairs: each kept together or not, and its skew
    if( !m_pairs.empty() )
        lines.emplace_back( _( "Pairs" ), PairText() );

    if( !m_bundleLayers.m_problems.empty() )
    {
        lines.emplace_back( _( "Accept" ),
                            wxString::Format( _( "refused: the bundle runs on %s and %s only" ),
                                              LayerName( m_bundleLayers.m_front ),
                                              LayerName( m_bundleLayers.m_other ) ) );
    }

    // (hero finding 7) What accept commits: the nets that connect, the rest stay ratsnest
    if( const std::vector<NET_HANDLE> left = UncommittedNets(); !left.empty() )
    {
        wxString names;

        for( NET_HANDLE net : left )
        {
            wxString name = Router()->GetInterface()->GetNetName( net );
            names += ( names.IsEmpty() ? wxString() : wxString( wxT( ", " ) ) )
                     + ( name.IsEmpty() ? wxString( wxT( "?" ) ) : name );
        }

        lines.emplace_back( _( "Commit" ),
                            wxString::Format( _( "accept commits the %d nets that connect; left "
                                                 "out, not committed (they stay ratsnest): %s" ),
                                              (int) m_bundle->Runs().size() - (int) left.size(),
                                              names ) );
    }

    if( m_bundleStale )
    {
        lines.emplace_back( _( "Spine" ), _( "gives no bundle as it is; the last one is shown, "
                                             "and cannot be accepted" ) );
    }

    if( aCountCollisions || m_collisionsCounted )
    {
        m_lastCollisions = wxString::Format( _( "%d (%d in the body, %d in the fans)" ),
                                             Collisions(), BodyCollisions(), FanCollisions() );
        lines.emplace_back( _( "Collisions" ), m_lastCollisions );

        if( Collisions() > 0 )
        {
            lines.emplace_back( _( "Accept" ), _( "refused while anything drawn collides: move "
                                                  "the spine clear of what is marked" ) );
        }
    }
    else if( !m_lastCollisions.IsEmpty() )
    {
        lines.emplace_back( _( "Collisions" ),
                            m_lastCollisions + wxT( " " ) + _( "at the last click" ) );
    }

    if( !( aCountCollisions || m_collisionsCounted ) && m_bundle->BlockedBothCount() > 0 )
    {
        lines.emplace_back( _( "Accept" ), _( "refused while the body runs through what is "
                                              "marked" ) );
    }

    return lines;
}


std::vector<BRAID_PLACER::ARRIVAL_HINT> BRAID_PLACER::ArrivalHints() const
{
    std::vector<ARRIVAL_HINT> hints;

    if( !m_bundle || !m_bundle->Plan() || !m_bundle->Plan()->IsValid() )
        return hints;

    const std::vector<int>& start = m_bundle->Plan()->StartOrder();
    const std::vector<int>& target = m_bundle->Plan()->TargetOrder();

    if( start.size() < 2 )
        return hints;

    // A pad row met from its other side gives its lanes in the reverse order across the spine.
    // The plan alone says what that costs (automatic groups both ways, so like for like).
    const int now = BRAID_PLAN( start, target, {} ).ViaCount();

    for( bool atEnd : { false, true } )
    {
        std::vector<int> mirroredStart = start;
        std::vector<int> mirroredTarget = target;

        if( atEnd )
            std::reverse( mirroredTarget.begin(), mirroredTarget.end() );
        else
            std::reverse( mirroredStart.begin(), mirroredStart.end() );

        const int mirrored = BRAID_PLAN( mirroredStart, mirroredTarget, {} ).ViaCount();

        if( mirrored < now )
        {
            ARRIVAL_HINT hint;
            hint.m_atEnd = atEnd;
            hint.m_vias = now;
            hint.m_mirroredVias = mirrored;
            hints.push_back( hint );
        }
    }

    return hints;
}


std::vector<BRAID_PLACER::UNDERPASS_HINT> BRAID_PLACER::UnderpassHints() const
{
    std::vector<UNDERPASS_HINT> hints;

    if( !m_bundle || !m_world || m_bundle->Underpasses().empty() )
        return hints;

    const BRAID_BUNDLE&        bundle = *m_bundle;
    const int                  front = m_bundleLayers.m_front;
    const double               reach = UNDERPASS_HINT_WIDTHS * bundle.Width();
    const std::set<NET_HANDLE> own( m_bundleNets.begin(), m_bundleNets.end() );

    // Which side of the spine aP is at arclength aS: +1 left, -1 right
    auto sideOf =
            [&]( const VECTOR2I& aP, double aS )
            {
                const VECTOR2D on( bundle.PointAt( aS ) );
                const VECTOR2D left = VECTOR2D( bundle.PointAt( aS, 1000.0 ) ) - on;

                return ( VECTOR2D( aP ) - on ).Dot( left ) >= 0.0 ? 1 : -1;
            };

    for( int k = 0; k < (int) bundle.Underpasses().size(); k++ )
    {
        const BRAID_BUNDLE::SPAN& under = bundle.Underpasses()[k];
        UNDERPASS_HINT            hint;
        std::set<const ITEM*>     seen;
        int                       side = 0;
        bool                      avoidable = true;

        hint.m_underpass = k;
        hint.m_vias = 2 * (int) bundle.Runs().size();

        // Each stretch blocked on the front layer inside the underpass: what lies across it
        for( const BRAID_BUNDLE::SPAN& blocked : bundle.Blocked( front ) )
        {
            if( !avoidable )
                break;

            if( blocked.m_s1 < under.m_s0 || blocked.m_s0 > under.m_s1 )
                continue;

            const double s = ( blocked.m_s0 + blocked.m_s1 ) / 2.0;
            const double half = bundle.HalfWidthAt( s ) + bundle.PitchAt( s );
            SEGMENT      probe( SEG( bundle.PointAt( s, half ), bundle.PointAt( s, -half ) ),
                                nullptr );

            probe.SetWidth( std::max( m_width, KiROUND( blocked.m_s1 - blocked.m_s0 ) ) );
            probe.SetLayer( front );

            NODE::OBSTACLES          obstacles;
            COLLISION_SEARCH_OPTIONS opts;
            opts.m_kindMask = ITEM::SEGMENT_T | ITEM::ARC_T;
            opts.m_differentNetsOnly = false;

            m_world->QueryColliding( &probe, obstacles, opts );

            for( const OBSTACLE& obstacle : obstacles )
            {
                ITEM* item = obstacle.m_item;

                if( !item || !item->Layers().Overlaps( front ) || own.count( item->Net() )
                    || seen.count( item ) || !item->OfKind( ITEM::SEGMENT_T | ITEM::ARC_T ) )
                {
                    continue;
                }

                // The whole track this piece is part of, up to its ends
                LINE track = m_world->AssembleLine( static_cast<LINKED_ITEM*>( item ) );

                for( const LINKED_ITEM* link : track.Links() )
                    seen.insert( link );

                seen.insert( item );

                if( track.PointCount() < 2 )
                    continue;

                // The end nearer the bundle that no other track goes on from
                std::optional<VECTOR2I> end;
                double                  endDistance = 0.0;

                for( const VECTOR2I& p : { track.CPoint( 0 ), track.CLastPoint() } )
                {
                    const JOINT* joint = m_world->FindJoint( p, front, item->Net() );

                    if( joint && joint->LinkCount( ITEM::SEGMENT_T | ITEM::ARC_T ) > 1 )
                        continue;

                    double distance = 0.0;
                    bundle.ArclengthAt( p, &distance );

                    const double edge = std::max( 0.0, distance - bundle.HalfWidth()
                                                               - bundle.Pitch() / 2.0 );

                    if( edge <= reach && ( !end || edge < endDistance ) )
                    {
                        end = p;
                        endDistance = edge;
                    }
                }

                // A track going on at both ends near here, or ending far away: no way round
                if( !end )
                {
                    avoidable = false;
                    break;
                }

                const int endSide = sideOf( *end, s );

                // Ends on both sides: one detour cannot go round them all
                if( side != 0 && endSide != side )
                {
                    avoidable = false;
                    break;
                }

                side = endSide;

                if( hint.m_tracks++ == 0 )
                {
                    hint.m_at = bundle.PointAt( s );
                    hint.m_net = item->Net();
                    hint.m_trackEnd = *end;
                }

                hint.m_endDistance = std::max( hint.m_endDistance, endDistance );
            }
        }

        if( avoidable && hint.m_tracks > 0 )
            hints.push_back( hint );
    }

    return hints;
}


/// Which way aTo is from aFrom, as a compass point (board y grows downward: north is up).
static wxString compassWord( const VECTOR2I& aFrom, const VECTOR2I& aTo )
{
    const double angle = std::atan2( -(double) ( aTo.y - aFrom.y ), (double) ( aTo.x - aFrom.x ) );
    const int    octant = ( (int) std::lround( angle / ( M_PI / 4.0 ) ) + 8 ) % 8;

    switch( octant )
    {
    case 0:  return _( "east" );
    case 1:  return _( "north-east" );
    case 2:  return _( "north" );
    case 3:  return _( "north-west" );
    case 4:  return _( "west" );
    case 5:  return _( "south-west" );
    case 6:  return _( "south" );
    default: return _( "south-east" );
    }
}


std::vector<std::pair<wxString, wxString>> BRAID_PLACER::HintText() const
{
    std::vector<std::pair<wxString, wxString>> lines;

    auto mm =
            [this]( double aIU )
            {
                return LengthText( aIU, 2 );
            };

    wxString approach;

    for( const ARRIVAL_HINT& hint : ArrivalHints() )
    {
        const int fewer = hint.m_vias - hint.m_mirroredVias;
        wxString  text;

        if( hint.m_atEnd )
            text = fewer == 1 ? _( "arriving at the end pads from the other side would need 1 "
                                   "fewer via (%d instead of %d)" )
                              : _( "arriving at the end pads from the other side would need %d "
                                   "fewer vias (%d instead of %d)" );
        else
            text = fewer == 1 ? _( "leaving the start pads from the other side would need 1 "
                                   "fewer via (%d instead of %d)" )
                              : _( "leaving the start pads from the other side would need %d "
                                   "fewer vias (%d instead of %d)" );

        text = fewer == 1 ? wxString::Format( text, hint.m_mirroredVias, hint.m_vias )
                          : wxString::Format( text, fewer, hint.m_mirroredVias, hint.m_vias );

        approach += ( approach.IsEmpty() ? wxString() : wxString( wxT( "; " ) ) ) + text;
    }

    if( !approach.IsEmpty() )
        lines.emplace_back( _( "Approach" ), approach );

    wxString underpasses;

    for( const UNDERPASS_HINT& hint : UnderpassHints() )
    {
        wxString netName = Router()->GetInterface()->GetNetName( hint.m_net );

        // A board's net handles are its nets
        if( netName.IsEmpty() && hint.m_net )
            netName = static_cast<NETINFO_ITEM*>( hint.m_net )->GetNetname();

        const wxString place = netName.IsEmpty()
                                       ? wxString::Format( _( "the underpass at (%s, %s)" ),
                                                           mm( hint.m_at.x ), mm( hint.m_at.y ) )
                                       : wxString::Format( _( "the underpass under %s at (%s, "
                                                              "%s)" ),
                                                           netName, mm( hint.m_at.x ),
                                                           mm( hint.m_at.y ) );

        const wxString way = wxString::Format( _( "%s to the %s" ), mm( hint.m_endDistance ),
                                               compassWord( hint.m_at, hint.m_trackEnd ) );

        const wxString text =
                hint.m_tracks == 1
                        ? wxString::Format( _( "%s costs %d vias: going round the end of that "
                                               "track (%s) avoids it" ),
                                            place, hint.m_vias, way )
                        : wxString::Format( _( "%s costs %d vias: going round the ends of those "
                                               "%d tracks (%s) avoids it" ),
                                            place, hint.m_vias, hint.m_tracks, way );

        underpasses += ( underpasses.IsEmpty() ? wxString() : wxString( wxT( "; " ) ) ) + text;
    }

    if( !underpasses.IsEmpty() )
        lines.emplace_back( _( "Underpass" ), underpasses );

    // Traced once each time the hints change, not every frame
    wxString traced;

    for( const auto& [label, text] : lines )
        traced += label + wxT( ": " ) + text + wxT( " " );

    if( traced != m_hintsTraced )
    {
        BRAID_TRACE( wxT( "hints: %s" ), traced.IsEmpty() ? wxString( wxT( "none" ) ) : traced );
        m_hintsTraced = traced;
    }

    return lines;
}


void BRAID_PLACER::buildBundle( bool aWithHead )
{
    // An edit never loses the bundle: when the spine as it is gives none, the last one stays
    // on show (and may not be committed) until an edit gives one again
    std::shared_ptr<BRAID_BUNDLE> last = std::move( m_bundle );
    std::vector<LINE>             lastLines = std::move( m_bundleLines );
    std::vector<NET_HANDLE>       lastNets = std::move( m_bundleNets );
    std::vector<DESTINATION>      lastDests = std::move( m_dests );
    std::vector<NOT_REACHED>      lastNotReached = std::move( m_notReached );
    const LAYERS                  lastLayers = m_bundleLayers;

    m_regroupHandlesValid = false;

    // Hysteresis for detours: each obstacle passed on the side the bundle on show passes it,
    // unless the other side has become clearly better.  Kept here, not in the bundle, so the
    // bundle stays a function of what it is given.
    if( last )
    {
        m_detourHints.clear();

        for( const BRAID_BUNDLE::DEFLECTION& d : last->Deflections() )
            m_detourHints.push_back( { d.m_at, d.m_shift > 0.0 ? 1 : -1 } );
    }

    m_marks.clear();
    buildFresh( aWithHead, last.get() );

    if( !m_bundle && m_editing && last )
    {
        m_bundle = std::move( last );
        m_bundleLines = std::move( lastLines );
        m_bundleNets = std::move( lastNets );
        m_dests = std::move( lastDests );
        m_notReached = std::move( lastNotReached );
        m_bundleLayers = lastLayers;
        m_bundleStale = true;
        markBlocked();
        return;
    }

    m_bundleStale = false;
    markBlocked();
}


void BRAID_PLACER::markBlocked()
{
    if( !m_bundle )
        return;

    const int front = m_bundleLayers.m_front;
    const int back = m_bundleLayers.m_other;

    for( const BRAID_BUNDLE::PROBLEM& problem : m_bundle->Problems() )
    {
        if( problem.m_kind != BRAID_BUNDLE::PROBLEM_KIND::BLOCKED_BOTH )
            continue;

        const double mid = ( problem.m_s0 + problem.m_s1 ) / 2.0;

        for( const BRAID_BUNDLE::RUN& run : m_bundle->Runs() )
        {
            bool down = false;

            for( const BRAID_BUNDLE::SPAN& span : run.m_backSpans )
                down |= span.m_s0 <= mid && mid <= span.m_s1;

            LINE mark;
            mark.SetNet( m_bundleNets[run.m_net] );
            mark.SetLayer( down ? back : front );

            // Wider than the lane: the preview draws the mark at the lane's own depth, under
            // the lane drawn first, so only what sticks out of the lane shows
            mark.SetWidth( std::max( m_width + 2 * m_clearance, m_bundle->Pitch() ) );
            mark.SetShape( m_bundle->LaneLine( run.m_net, problem.m_s0, problem.m_s1 ) );
            mark.Mark( MK_VIOLATION );
            m_marks.push_back( mark );
        }
    }
}


wxString BRAID_PLACER::CommitRefusal() const
{
    if( !IsBundle() || !m_bundle )
        return wxEmptyString;

    if( m_bundleStale )
    {
        return _( "Not accepted: the spine as it is gives no bundle (the last one is shown); "
                  "move the vertex back" );
    }

    if( !m_bundleLayers.m_problems.empty() )
    {
        return wxString::Format( _( "Not accepted: %s; the bundle runs on %s and %s only" ),
                                 m_bundleLayers.m_problems.front(),
                                 LayerName( m_bundleLayers.m_front ),
                                 LayerName( m_bundleLayers.m_other ) );
    }

    for( const BRAID_BUNDLE::PROBLEM& problem : m_bundle->Problems() )
    {
        if( problem.m_kind == BRAID_BUNDLE::PROBLEM_KIND::OVERRUN )
        {
            return _( "Not accepted: the stages need more spine than there is (the body runs "
                      "past the spine's end); lengthen the spine or regroup" );
        }
    }

    // A few nets left out are the user's to finish; a bundle that connects none is nothing
    if( ConnectedNets() == 0 )
    {
        return _( "Not accepted: no net would be connected (every net is left out or its "
                  "destination not reached); move the spine to the pads" );
    }

    // Everything drawn: the body and the fans.  Nets the fans left out are not drawn.
    const int all = Collisions();

    if( all == 0 )
        return wxEmptyString;

    const int body = BodyCollisions();
    const int fan = FanCollisions();
    const int both = m_bundle->BlockedBothCount();

    if( both > 0 )
    {
        return wxString::Format( _( "Not accepted: blocked on both layers at %d place(s), %d "
                                    "body pieces collide (marked); move the spine clear" ),
                                 both, body );
    }

    if( fan > 0 && body == 0 )
    {
        return wxString::Format( _( "Not accepted: %d fan pieces collide (marked); move the "
                                    "spine's end" ), fan );
    }

    return wxString::Format( _( "Not accepted: %d pieces collide (%d in the body, marked); move "
                                "the spine clear" ), all, body );
}


int BRAID_PLACER::FanCollisions() const
{
    int count = 0;

    for( const COLLISION& collision : CollisionList() )
    {
        if( collision.m_fan )
            count++;
    }

    return count;
}


wxString BRAID_PLACER::DirectWhyText() const
{
    using KIND = BRAID_BUNDLE::DIRECT_REFUSAL;

    if( !m_bundle )
        return wxEmptyString;

    const BRAID_BUNDLE::DIRECT_WHY& why = m_bundle->DirectWhy();
    const wxString net = why.m_net >= 0 ? NetName( why.m_net ) : wxString();

    switch( why.m_kind )
    {
    case KIND::NONE:
        return wxEmptyString;

    case KIND::STAGES:
        return wxString::Format( _( "not pad to pad: the rows' orders cross (%d stages)" ),
                                 why.m_count );

    case KIND::PEELS:
        return _( "not pad to pad: nets leave along the way (peel-offs)" );

    case KIND::NOT_FACING:
        return wxString::Format( _( "not pad to pad: %s's pads do not face each other (%.0f "
                                    "degrees off)" ),
                                 net, why.m_angle );

    case KIND::OFF_FRONT:
        return wxString::Format( _( "not pad to pad: %s's pads are not both on %s" ), net,
                                 LayerName( m_bundleLayers.m_front ) );

    case KIND::UNPAIRED:
        return _( "not pad to pad: not every net has a pad in each row" );

    case KIND::ORDER:
        return _( "not pad to pad: the rows are not in the same order across" );

    case KIND::TOO_CLOSE:
        return _( "not pad to pad: the rows are too close" );

    case KIND::NO_BETTER:
        return wxString::Format( _( "not pad to pad: it connects %d nets, no more than the body, which needs "
                                    "no vias" ),
                                 why.m_count );

    case KIND::BLOCKED:
    {
        wxString what = _( "the pads or the next net's curve" );

        if( why.m_other )
        {
            // What the probe hit, by name
            SEGMENT probe( why.m_seg, why.m_net >= 0 && why.m_net < (int) m_bundleNets.size()
                                              ? m_bundleNets[why.m_net]
                                              : nullptr );
            probe.SetWidth( m_width );
            probe.SetLayer( why.m_layer );

            COLLISION_SEARCH_OPTIONS opts;
            opts.m_limitCount = 1;

            what = wxString::Format( _( "other copper at (%.2f, %.2f) on %s" ),
                                     ( why.m_seg.A.x + why.m_seg.B.x ) / 2e6,
                                     ( why.m_seg.A.y + why.m_seg.B.y ) / 2e6,
                                     LayerName( why.m_layer ) );

            if( std::optional<OBSTACLE> hit = m_world->CheckColliding( &probe, opts ) )
            {
                const ITEM*    item = hit->m_item;
                const wxString itemNet = item ? Router()->GetInterface()->GetNetName( item->Net() )
                                              : wxString();

                if( item && item->Parent() && item->Parent()->Type() == PCB_PAD_T )
                    what = padText( item );
                else if( item && item->Kind() == ITEM::VIA_T )
                    what = wxString::Format( _( "a via of %s" ), itemNet );
                else if( item && ( item->Kind() == ITEM::SEGMENT_T || item->Kind() == ITEM::ARC_T ) )
                    what = wxString::Format( _( "a track of %s" ), itemNet );

                what += wxString::Format( _( " at (%.2f, %.2f) on %s" ),
                                          ( why.m_seg.A.x + why.m_seg.B.x ) / 2e6,
                                          ( why.m_seg.A.y + why.m_seg.B.y ) / 2e6,
                                          LayerName( why.m_layer ) );
            }
        }

        return wxString::Format( _( "not pad to pad: %d of the nets' curves blocked, %s's by %s" ),
                                 why.m_blocked, net, what );
    }
    }

    return wxEmptyString;
}


std::vector<wxString> BRAID_PLACER::FanGapText() const
{
    std::vector<wxString> out;

    if( !m_bundle )
        return out;

    for( const BRAID_BUNDLE::FAN_GAP& gap : m_bundle->FanGaps() )
    {
        wxString name;

        if( gap.m_net >= 0 && gap.m_net < (int) m_bundleNets.size() )
        {
            NET_HANDLE net = m_bundleNets[gap.m_net];

            name = Router()->GetInterface()->GetNetName( net );

            // A board's net handles are its nets
            if( name.IsEmpty() && net )
                name = static_cast<NETINFO_ITEM*>( net )->GetNetname();
        }

        if( name.IsEmpty() )
            name = wxString::Format( wxT( "#%d" ), gap.m_net );

        if( gap.m_peel )
        {
            const BRAID_BUNDLE::EXIT* exit = m_bundle->ExitOf( gap.m_net );

            out.push_back( wxString::Format( exit && !exit->m_drawn
                                                     ? _( "%s: left out where it would leave (see "
                                                          "Problems)" )
                                                     : _( "%s: no clear path to its pad from its "
                                                          "exit" ),
                                             name ) );
            continue;
        }

        out.push_back( wxString::Format( gap.m_atEnd ? _( "%s: no clear path to its pad at the end" )
                                                     : _( "%s: no clear path to its pad at the start" ),
                                         name ) );
    }

    return out;
}


void BRAID_PLACER::buildFresh( bool aWithHead, const BRAID_BUNDLE* aPrevious )
{
    using CLOCK = std::chrono::steady_clock;

    m_bundle.reset();
    m_bundleLines.clear();
    m_bundleNets.clear();
    m_collisions.clear();
    m_collisionsCounted = false;
    m_bundleMs = 0.0;
    m_collisionMs = 0.0;

    // The layers first: the status names them even when the spine gives no bundle
    LAYERS layers = workOutLayers();
    m_bundleLayers = layers;

    std::vector<VECTOR2I> spine = spinePoints( aWithHead );

    if( spine.size() < 2 )
        return;

    // Each net's end is its other pad nearest the spine's end, of those on the front layer when
    // it has any, else of those on the other layer (the fan reaches it through a via); a net
    // with none drops out.  An end on neither layer is a problem: no via goes there.
    std::vector<BRAID_BUNDLE::PAD_END> starts;
    std::vector<BRAID_BUNDLE::PAD_END> ends;
    std::set<const ITEM*>              ownPads;

    m_dests.clear();
    m_notReached.clear();

    // Each net's destination, and how far it lies from the spine as drawn: with peel-offs, a
    // net whose destination the spine passes nowhere near is not reached, said in words, not
    // drawn across the board (unless no net is reached yet: the spine is still being drawn)
    struct FOUND
    {
        VECTOR2I m_pos;
        ITEM*    m_item = nullptr;
        bool     m_beside = false;
        double   m_off = 0.0;
        double   m_reach = 0.0;
        bool     m_ok = false;
    };

    std::vector<FOUND> found( m_bundlePads.size() );
    bool               anyReached = false;

    for( size_t i = 0; i < m_bundlePads.size(); i++ )
    {
        FOUND& f = found[i];

        f.m_ok = findDestination( m_bundlePads[i].m_net, m_bundlePads[i].m_item, spine, layers,
                                  f.m_pos, &f.m_item, f.m_beside );

        if( !f.m_ok )
            continue;

        f.m_off = std::numeric_limits<double>::max();

        for( size_t k = 0; k + 1 < spine.size(); k++ )
            f.m_off = std::min( f.m_off, (double) SEG( spine[k], spine[k + 1] ).Distance( f.m_pos ) );

        f.m_reach = destinationReachAt( spine, f.m_pos );
        anyReached |= f.m_off <= f.m_reach;
    }

    for( size_t i = 0; i < m_bundlePads.size(); i++ )
    {
        const BUNDLE_PAD& pad = m_bundlePads[i];
        VECTOR2I          endPos = found[i].m_pos;
        ITEM*             endItem = found[i].m_item;
        bool              beside = found[i].m_beside;

        if( !found[i].m_ok )
            continue;

        if( m_peelOffs && anyReached && found[i].m_off > found[i].m_reach )
        {
            m_notReached.push_back( { pad.m_net, endItem, found[i].m_off } );
            continue;
        }

        m_dests.push_back( { endItem, endPos, beside, m_peelToEnd.count( pad.m_net ) > 0,
                             connectedPads( pad.m_item ).count( endItem ) > 0 } );

        if( !endItem->Layers().Overlaps( layers.m_front ) )
        {
            if( endItem->Layers().Overlaps( layers.m_other ) )
            {
                layers.m_otherLayerPads.push_back( padText( endItem ) );
            }
            else if( padEnd( endItem, 0, layers ).m_ownLayer >= 0 )
            {
                // Reached by a via beside it, the last track on its own layer
                layers.m_ownLayerPads.push_back( padText( endItem ) );
            }
            else
            {
                layers.m_problems.push_back(
                        wxString::Format( _( "end pad %s is on neither %s nor %s" ),
                                          padText( endItem ), LayerName( layers.m_front ),
                                          LayerName( layers.m_other ) ) );
            }
        }

        int index = (int) m_bundleNets.size();
        m_bundleNets.push_back( pad.m_net );
        starts.push_back( padEnd( pad.m_item, index, layers ) );
        ends.push_back( padEnd( endItem, index, layers ) );
        ownPads.insert( pad.m_item );
        ownPads.insert( endItem );
    }

    if( starts.empty() )
        return;

    // The rules between the bundle nets on these layers: the lane gap's and the vias' least
    rulesBetweenNets( layers );

    // Cached answers hold while nothing a probe depends on has changed
    PROBE_CONTEXT context;
    context.m_width = m_width;
    context.m_clearance = m_clearance;
    context.m_viaDiameter = m_viaDiameter;
    context.m_viaDrill = m_viaDrill;
    context.m_viaType = m_viaType;
    context.m_nets = m_bundleNets;
    context.m_ownPads = ownPads;

    if( !( context == m_probeContext ) || m_probeCache.size() > MAX_CACHED_PROBES )
    {
        m_probeCache.clear();
        m_probeContext = std::move( context );
    }

    BRAID_BUNDLE::PARAMS params;
    params.m_trackWidth = m_width;
    params.m_clearance = m_clearance;
    params.m_viaClearance = m_viaClearance;
    params.m_viaDiameter = m_viaDiameter;
    params.m_viaDrill = m_viaDrill;
    params.m_holeClearance = m_holeClearance;
    params.m_frontLayer = layers.m_front;
    params.m_backLayer = layers.m_other;
    params.m_uniformPitch = m_uniformPitch;
    params.m_laneGap = m_laneGap;
    params.m_rampSlope = m_rampSlope;
    params.m_fan = m_fanParams;
    params.m_minCornerRadius = m_minBendRadius;
    params.m_crossingSlope = m_crossingSlope;
    params.m_crossingLead = m_crossingLead;

    // Differential pairs among the bundle's nets, as KiCad finds them (the _P/_N, +/- names),
    // and their gap from the rules: each pair planned as one unit, the lanes at its gap
    m_pairs.clear();
    m_pairGap = 0;

    if( RULE_RESOLVER* resolver = Router()->GetRuleResolver() )
    {
        std::map<NET_HANDLE, int> index;

        for( int i = 0; i < (int) m_bundleNets.size(); i++ )
            index[m_bundleNets[i]] = i;

        for( int i = 0; i < (int) m_bundleNets.size(); i++ )
        {
            NET_HANDLE coupled = resolver->DpCoupledNet( m_bundleNets[i] );

            if( !coupled || !index.count( coupled ) || resolver->DpNetPolarity( m_bundleNets[i] ) <= 0 )
                continue;

            m_pairs.emplace_back( i, index[coupled] );

            SEGMENT    a, b;
            CONSTRAINT constraint;

            a.SetNet( m_bundleNets[i] );
            a.SetLayer( layers.m_front );
            b.SetNet( coupled );
            b.SetLayer( layers.m_front );

            if( resolver->QueryConstraint( CONSTRAINT_TYPE::CT_DIFF_PAIR_GAP, &a, &b, layers.m_front,
                                           &constraint ) )
            {
                m_pairGap = std::max( m_pairGap, constraint.m_Value.Opt() );
            }
        }
    }

    params.m_pairs = m_pairs;
    params.m_layerChange = m_layerChange;

    // Lanes one pitch apart: a pair's gap wider than the lane gap widens them all (the pairs at
    // their gap, the others wider than they need); a narrower one cannot be had, the lanes
    // keeping the clearance between every two nets (the status says so)
    if( !m_pairs.empty() && m_laneGap == 0 && m_pairGap > m_clearance )
        params.m_laneGap = m_pairGap;

    if( !m_pairs.empty() )
    {
        BRAID_TRACE( wxT( "pairs: %d, gap %.3f mm (rules), lanes %.3f mm apart" ), (int) m_pairs.size(),
                     m_pairGap / 1e6,
                     std::max( m_clearance, params.m_laneGap ) / 1e6 );
    }

    // Peel-offs, the user's exits by bundle net index
    params.m_peel.m_enabled = m_peelOffs;
    params.m_peel.m_narrowing = m_narrowing;
    params.m_peel.m_peelLength = m_peelLength;
    params.m_peel.m_rowAlongside = m_rowAlongside;
    params.m_peel.m_rowPads = m_rowPads;
    params.m_peel.m_rowAngle = m_rowAngle;

    for( int i = 0; i < (int) m_bundleNets.size(); i++ )
    {
        if( auto it = m_peelNudges.find( m_bundleNets[i] ); it != m_peelNudges.end() )
            params.m_peel.m_nudges[i] = it->second;

        if( m_peelToEnd.count( m_bundleNets[i] ) )
            params.m_peel.m_toEnd.insert( i );
    }

    // The probes ask the live world, with the rule resolver's clearances.  A probe carrying a
    // bundle net lets that net's own copper through; without one (-1) every copper counts,
    // except the bundle's own start and end pads (and their holes): the bundle leaves and
    // reaches them, so they never block it or push it aside.
    COLLISION_SEARCH_OPTIONS opts;
    opts.m_limitCount = 1;

    // No clearance is larger than the world's worst case, which its index searches by (and a
    // little over, for the rounding in the collision test)
    const int  reach = m_world->GetMaxClearance() + 2;
    const bool shortCuts = m_shortCuts;

    // (The pads shared, not copied: every probe copies its options, the filter with them, twice)
    auto ownPadSet = std::make_shared<const std::set<const ITEM*>>( ownPads );

    opts.m_filter =
            [ownPadSet, reach, shortCuts]( const ITEM* aCandidate, const ITEM* aProbe )
            {
                const ITEM* owner = aCandidate->OfKind( ITEM::HOLE_T ) ? aCandidate->ParentPadVia()
                                                                         : aCandidate;
                return !ownPadSet->count( owner )
                       && ( !shortCuts || mayCollide( aCandidate, aProbe, reach ) );
            };

    NODE*                   world = m_world;
    std::vector<NET_HANDLE> nets = m_bundleNets;

    // Copper of arcs bows past the chords the bundle is probed along by up to a chord error,
    // and a fitted arc strays up to one more from its curve: the track probes are that much
    // wider each side, and keyed apart from the chords' (BRAID_FAN_PARAMS::m_arcs)
    const bool              arcs = m_fanParams.m_arcs;
    const int               width = m_width + ( arcs ? 4 * std::max( 0, m_fanParams.m_chordError ) : 0 );
    const int               arcKey = arcs ? ( 1 << 22 ) : 0;
    const int               viaDiameter = m_viaDiameter;
    const int               viaDrill = m_viaDrill;
    const VIATYPE           viaType = layers.m_viaType;
    const PNS_LAYER_RANGE   probeVia = layers.m_viaLayers;

    // A via probe is keyed by the span it asks about (no track probe has a negative layer), so
    // answers for another pair stay good when the other layer changes back
    const int viaKey = -1 - ( probeVia.Start() * 256 + probeVia.End() );

    // The world does not change while a bundle is drawn or edited: an answer once given holds
    auto cached =
            [this]( const PROBE_KEY& aKey, const auto& aAsk )
            {
                if( !m_probeCaching )
                {
                    m_cacheMisses++;
                    return aAsk();
                }

                auto it = m_probeCache.find( aKey );

                if( it != m_probeCache.end() )
                {
                    m_cacheHits++;
                    return it->second;
                }

                m_cacheMisses++;

                bool hit = aAsk();
                m_probeCache.emplace( aKey, hit );

                return hit;
            };

    params.m_trackBlocked =
            [cached, world, nets, width, arcKey, opts]( const SEG& aSeg, int aLayer, int aNet )
            {
                return cached( { aSeg.A.x, aSeg.A.y, aSeg.B.x, aSeg.B.y, aLayer + arcKey, aNet },
                               [&]()
                               {
                                   SEGMENT probe( aSeg, aNet >= 0 ? nets[aNet] : nullptr );
                                   probe.SetWidth( width );
                                   probe.SetLayer( aLayer );
                                   return world->CheckColliding( &probe, opts ).has_value();
                               } );
            };

    // A via is blocked by copper on every layer it spans, and its hole by what such a hole hits
    params.m_viaBlocked =
            [cached, world, nets, viaDiameter, viaDrill, viaType, probeVia, viaKey,
             opts]( const VECTOR2I& aPos, int aNet )
            {
                return cached( { aPos.x, aPos.y, aPos.x, aPos.y, viaKey, aNet },
                               [&]()
                               {
                                   VIA probe( aPos, probeVia, viaDiameter, viaDrill,
                                              aNet >= 0 ? nets[aNet] : nullptr, viaType );
                                   return world->CheckColliding( &probe, opts ).has_value();
                               } );
            };

    // Fan probes (milestone 8) see every copper but the net's own: the bundle's other pads are
    // what a fan piece must keep off.  Keyed apart from the body's probes.
    COLLISION_SEARCH_OPTIONS fanOpts;
    fanOpts.m_limitCount = 1;

    if( shortCuts )
    {
        fanOpts.m_filter =
                [reach]( const ITEM* aCandidate, const ITEM* aProbe )
                {
                    return mayCollide( aCandidate, aProbe, reach );
                };
    }

    constexpr int FAN_KEY = 1 << 20;

    params.m_fanTrackBlocked =
            [cached, world, nets, width, arcKey, fanOpts]( const SEG& aSeg, int aLayer, int aNet )
            {
                return cached( { aSeg.A.x, aSeg.A.y, aSeg.B.x, aSeg.B.y,
                                 aLayer + FAN_KEY + arcKey, aNet },
                               [&]()
                               {
                                   SEGMENT probe( aSeg, aNet >= 0 ? nets[aNet] : nullptr );
                                   probe.SetWidth( width );
                                   probe.SetLayer( aLayer );
                                   return world->CheckColliding( &probe, fanOpts ).has_value();
                               } );
            };

    params.m_fanViaBlocked =
            [cached, world, nets, viaDiameter, viaDrill, viaType, probeVia, viaKey,
             fanOpts]( const VECTOR2I& aPos, int aNet )
            {
                return cached( { aPos.x, aPos.y, aPos.x, aPos.y, viaKey - FAN_KEY, aNet },
                               [&]()
                               {
                                   VIA probe( aPos, probeVia, viaDiameter, viaDrill,
                                              aNet >= 0 ? nets[aNet] : nullptr, viaType );
                                   return world->CheckColliding( &probe, fanOpts ).has_value();
                               } );
            };

    params.m_fanWalk =
            [this, layers]( const SHAPE_LINE_CHAIN& aPath, int aLayer, int aNet,
                            const std::vector<BRAID_BUNDLE::COPPER>& aOthers )
            {
                return walkFan( aPath, aLayer, aNet, aOthers, layers );
            };

    params.m_previous = m_shortCuts ? aPrevious : nullptr;
    params.m_stageNudges = m_stageNudges;
    params.m_detourHints = m_detourHints;

    // Hand-made groups in bundle nets; a net that dropped out (no end pad) drops from its group
    if( m_groups )
    {
        std::map<NET_HANDLE, int> index;

        for( int i = 0; i < (int) m_bundleNets.size(); i++ )
            index[m_bundleNets[i]] = i;

        std::vector<std::vector<int>> groups;

        for( const std::vector<NET_HANDLE>& g : *m_groups )
        {
            std::vector<int> members;

            for( NET_HANDLE net : g )
            {
                if( index.count( net ) )
                    members.push_back( index[net] );
            }

            if( !members.empty() )
                groups.push_back( std::move( members ) );
        }

        params.m_groups = std::move( groups );
    }

    // Every probe is a new temporary item to the resolver's cache; keep it to this rebuild
    if( Router()->GetRuleResolver() )
        Router()->GetRuleResolver()->ClearTemporaryCaches();

    CLOCK::time_point t0 = CLOCK::now();

    m_bundle = std::make_shared<BRAID_BUNDLE>( starts, ends, spine, params );
    m_bundleLayers = layers;

    m_bundleMs = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();

    if( !m_bundle->IsValid() )
    {
        m_bundle.reset();
        return;
    }

    BRAID_TRACE( wxT( "rebuild: %d nets, %d vias, %s, %.1f ms" ), (int) m_bundle->Runs().size(),
                 m_bundle->ViaCount(), LayerPairText(), m_bundleMs );

    for( const wxString& problem : layers.m_problems )
        BRAID_TRACE( wxT( "  layer problem: %s" ), problem );

    for( const wxString& pad : layers.m_otherLayerPads )
        BRAID_TRACE( wxT( "  end pad on %s only, a via near it: %s" ), LayerName( layers.m_other ),
                     pad );

    if( m_bundle->Direct() )
        BRAID_TRACE( wxT( "  facing rows: no body, every net one curve from pad to pad" ) );

    BRAID_TRACE( wxT( "  fans: body cut back %.2f mm at the start, %.2f mm at the end; %d hops, "
                      "%d walked, %d vias saved, %d left out; %d fan probes; reused %s/%s" ),
                 m_bundle->TrimStart() / 1e6, m_bundle->TrimEnd() / 1e6, m_bundle->FanHops(),
                 m_bundle->FanWalks(), m_bundle->ViasSaved(), (int) m_bundle->FanGaps().size(),
                 m_bundle->FanProbeCount(), m_bundle->FanReused( 0 ) ? wxT( "start" ) : wxT( "-" ),
                 m_bundle->FanReused( 1 ) ? wxT( "end" ) : wxT( "-" ) );

    for( const wxString& gap : FanGapText() )
        BRAID_TRACE( wxT( "  left out: %s" ), gap );

    // Peel-offs: each net's destination, each exit, each problem
    if( m_bundle->PeelsOff() )
    {
        for( int i = 0; i < (int) m_dests.size(); i++ )
        {
            if( m_dests[i].m_beside && !m_bundle->ExitOf( i ) )
                continue;

            if( m_dests[i].m_beside )
                BRAID_TRACE( wxT( "  destination %s: %s, the first pad beside the spine" ),
                             NetName( i ), padText( m_dests[i].m_pad ) );
        }

        for( const BRAID_BUNDLE::EXIT& e : m_bundle->Exits() )
        {
            BRAID_TRACE( wxT( "  exit %s: %s at %.2f mm (wants %.2f), rank %d, on layer %d, %s" ),
                         NetName( e.m_net ), BRAID_EXITS::SideName( e.m_side ), e.m_s / 1e6,
                         e.m_pref / 1e6, e.m_rank, e.m_layer,
                         !e.m_drawn                            ? wxT( "left out at its exit" )
                         : e.m_how == BRAID_BUNDLE::FAN_HOW::NONE ? wxT( "no clear peel" )
                                                                  : wxT( "peeled" ) );
        }

        for( const auto& [at, text] : ExitProblemText() )
            BRAID_TRACE( wxT( "  exit problem at %.2f mm: %s" ), at / 1e6, text );
    }

    const PNS_LAYER_RANGE viaLayers = layers.m_viaLayers;

    for( const BRAID_BUNDLE::RUN& run : m_bundle->Runs() )
    {
        NET_HANDLE net = m_bundleNets[run.m_net];

        for( const BRAID_BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
            {
                // The preview draws a via at the end of the line before it
                if( !m_bundleLines.empty() )
                {
                    m_bundleLines.back().AppendVia( VIA( piece.m_pos, viaLayers, m_viaDiameter,
                                                         m_viaDrill, net, layers.m_viaType ) );
                }

                continue;
            }

            LINE line;
            line.SetNet( net );
            line.SetLayer( piece.m_layer );
            line.SetWidth( NetTrackWidth( net ) );
            line.SetShape( piece.m_line );
            m_bundleLines.push_back( line );
        }
    }
}


SHAPE_LINE_CHAIN BRAID_PLACER::walkFan( const SHAPE_LINE_CHAIN& aPath, int aLayer, int aNet,
                                        const std::vector<BRAID_BUNDLE::COPPER>& aOthers,
                                        const LAYERS& aLayers ) const
{
    if( !m_world || aNet < 0 || aNet >= (int) m_bundleNets.size() )
        return SHAPE_LINE_CHAIN();

    // A branch of the world with the bundle's own copper near the fan in it, so the walk keeps
    // off the other nets' lanes and fan pieces as well as the board
    std::unique_ptr<NODE>    branch( m_world->Branch() );
    std::vector<const ITEM*> added;

    // Only what lies near the path (BRAID_FAN_PARAMS::m_walkMargin) and on its layer: the walk
    // cannot reach further, and the fan checks what it gets against all of its copper anyway
    BOX2I near = aPath.BBox();
    near.Inflate( std::max( 0, m_fanParams.m_walkMargin ) + m_width + m_clearance + m_viaDiameter );

    // The tracks run on in chains of short chords (the curves): consecutive segments of one
    // net that join are one chain, drawn for the walk within BRAID_FAN_PARAMS::m_walkTolerance
    // and that much wider, so the walk goes round a few long hulls, not hundreds of short ones.
    // What it gives is checked against the copper as it is.
    const int tolerance = std::max( 0, m_fanParams.m_walkTolerance );

    auto netOf =
            [&]( int aNet ) -> NET_HANDLE
            {
                return aNet >= 0 && aNet < (int) m_bundleNets.size() ? m_bundleNets[aNet] : nullptr;
            };

    auto addChain =
            [&]( const std::vector<VECTOR2I>& aPts, int aNetIndex )
            {
                // Within the tolerance of a chord, every point between: the chord stands for them
                std::vector<VECTOR2I> kept = { aPts.front() };
                size_t                anchor = 0;

                for( size_t i = 1; i + 1 < aPts.size(); i++ )
                {
                    const SEG chord( aPts[anchor], aPts[i + 1] );
                    bool      close = true;

                    for( size_t k = anchor + 1; k <= i && close; k++ )
                        close = chord.Distance( aPts[k] ) <= tolerance;

                    if( !close )
                    {
                        kept.push_back( aPts[i] );
                        anchor = i;
                    }
                }

                kept.push_back( aPts.back() );

                for( size_t i = 0; i + 1 < kept.size(); i++ )
                {
                    if( kept[i] == kept[i + 1] )
                        continue;

                    std::unique_ptr<SEGMENT> seg = std::make_unique<SEGMENT>(
                            SEG( kept[i], kept[i + 1] ), netOf( aNetIndex ) );
                    seg->SetWidth( m_width + 2 * tolerance );
                    seg->SetLayer( aLayer );

                    const ITEM* raw = seg.get();

                    if( branch->Add( std::move( seg ) ) )
                        added.push_back( raw );
                }
            };

    std::vector<VECTOR2I> chain;
    int                   chainNet = -1;

    for( const BRAID_BUNDLE::COPPER& c : aOthers )
    {
        if( ( c.m_layer >= 0 && c.m_layer != aLayer )
            || !near.Intersects( BOX2I( c.m_seg.A, c.m_seg.B - c.m_seg.A ).Normalize() ) )
        {
            continue;
        }

        if( c.m_layer < 0 )
        {
            std::unique_ptr<VIA> via = std::make_unique<VIA>( c.m_seg.A, aLayers.m_viaLayers,
                                                              m_viaDiameter, m_viaDrill,
                                                              netOf( c.m_net ), aLayers.m_viaType );
            added.push_back( via.get() );

            if( via->Hole() )
                added.push_back( via->Hole() );

            branch->Add( std::move( via ) );
            continue;
        }

        if( c.m_seg.A == c.m_seg.B )
            continue;

        if( !chain.empty() && ( c.m_net != chainNet || c.m_seg.A != chain.back() ) )
        {
            addChain( chain, chainNet );
            chain.clear();
        }

        if( chain.empty() )
            chain.push_back( c.m_seg.A );

        chain.push_back( c.m_seg.B );
        chainNet = c.m_net;
    }

    if( chain.size() >= 2 )
        addChain( chain, chainNet );

    LINE line;
    line.SetNet( m_bundleNets[aNet] );
    line.SetLayer( aLayer );
    line.SetWidth( m_width );
    line.SetShape( aPath );

    // PNS's own WALKAROUND, done here so that the walk is a function of the geometry alone: it
    // takes the items of a cluster in the order of their addresses (a std::set of OBSTACLEs)
    // and gives up on a cluster after a wall-clock timeout, so the same fan walked twice could
    // come out two ways.  Here the obstacles go in a fixed geometric order, nearest-obstacle
    // ties go the same way, and the budget is counted in work (BRAID_FAN_PARAMS::m_walkSteps,
    // m_walkHulls).
    NODE*                    node = branch.get();
    RULE_RESOLVER*           resolver = node->GetRuleResolver();
    const bool               boxHulls =
            Settings().GetCornerMode() == DIRECTION_45::MITERED_90
            || Settings().GetCornerMode() == DIRECTION_45::ROUNDED_90;
    COLLISION_SEARCH_OPTIONS opts;
    opts.m_useClearanceEpsilon = false;

    // A fixed order for items: kind, layers, the box of their shape on the walk's layer, and a
    // segment's ends (two segments may share a box)
    using ITEM_KEY = std::tuple<int, int, int, int, int, int, int, int, int, int, int>;

    auto keyOf =
            [&]( const ITEM* aItem ) -> ITEM_KEY
            {
                const SHAPE* shape = aItem->Shape( aLayer );
                const BOX2I  box = shape ? shape->BBox() : BOX2I();
                VECTOR2I     a, b;

                if( aItem->Kind() == ITEM::SEGMENT_T )
                {
                    a = static_cast<const SEGMENT*>( aItem )->Seg().A;
                    b = static_cast<const SEGMENT*>( aItem )->Seg().B;

                    if( std::tie( b.x, b.y ) < std::tie( a.x, a.y ) )
                        std::swap( a, b );
                }

                return { (int) aItem->Kind(), aItem->Layers().Start(), aItem->Layers().End(),
                         box.GetX(), box.GetY(), box.GetWidth(), box.GetHeight(), a.x, a.y, b.x,
                         b.y };
            };

    auto hullOf =
            [&]( const ITEM* aItem, int aThickness, const LINE& aLine )
            {
                const int clearance = node->GetClearance( aItem, &aLine, false )
                                      + ( aThickness ? 0 : aLine.Width() / 2 );
                SHAPE_LINE_CHAIN hull = resolver->HullCache( aItem, clearance, aThickness,
                                                             aLine.Layer() );

                if( boxHulls )
                {
                    const BOX2I      box = hull.BBox();
                    SHAPE_LINE_CHAIN square;
                    square.Append( box.GetLeft(), box.GetTop() );
                    square.Append( box.GetRight(), box.GetTop() );
                    square.Append( box.GetRight(), box.GetBottom() );
                    square.Append( box.GetLeft(), box.GetBottom() );
                    square.SetClosed( true );
                    return square;
                }

                return hull;
            };

    // The obstacle the line meets first along itself; ties to the lower key
    auto nearest =
            [&]( const LINE& aLine ) -> const ITEM*
            {
                NODE::OBSTACLES found;

                for( int i = 0; i < aLine.CLine().SegmentCount(); i++ )
                {
                    const SEGMENT s( aLine, aLine.CLine().CSegment( i ) );
                    node->QueryColliding( &s, found, opts );
                }

                const ITEM* best = nullptr;
                int         bestDist = INT_MAX;
                ITEM_KEY    bestKey;

                for( const OBSTACLE& obstacle : found )
                {
                    std::vector<SHAPE_LINE_CHAIN::INTERSECTION> ips;
                    HullIntersection( hullOf( obstacle.m_item, 0, aLine ), aLine.CLine(), ips );

                    int dist = INT_MAX;

                    for( const SHAPE_LINE_CHAIN::INTERSECTION& ip : ips )
                    {
                        if( ip.valid )
                            dist = std::min( dist, aLine.CLine().PathLength( ip.p, ip.index_their ) );
                    }

                    const ITEM_KEY key = keyOf( obstacle.m_item );

                    if( !best || dist < bestDist || ( dist == bestDist && key < bestKey ) )
                    {
                        best = obstacle.m_item;
                        bestDist = dist;
                        bestKey = key;
                    }
                }

                return best;
            };

    const int           maxSteps = std::max( 1, m_fanParams.m_walkSteps );
    int                 hulls = std::max( 1, m_fanParams.m_walkHulls );
    const double        initial = std::max<double>( 1.0, aPath.Length() );
    std::optional<LINE> best;

    for( bool cw : { true, false } )
    {
        LINE walked( line );
        bool done = false;
        bool stuck = false;

        for( int step = 0; step < maxSteps && !done && !stuck; step++ )
        {
            const ITEM* obstacle = nearest( walked );

            if( !obstacle )
            {
                done = true;
                break;
            }

            // The obstacle and what touches it, as WALKAROUND gathers them (TOPOLOGY::
            // AssembleCluster, without the line assembly it does only to measure the cluster),
            // in a fixed order
            const int                margin = 2 * node->GetClearance( obstacle, &walked, false )
                                              + walked.Width();
            std::vector<const ITEM*> items = { obstacle };
            std::set<const ITEM*>    seen = { obstacle };
            COLLISION_SEARCH_OPTIONS touching;

            touching.m_differentNetsOnly = false;
            touching.m_overrideClearance = margin;

            for( size_t q = 0; q < items.size(); q++ )
            {
                NODE::OBSTACLES found;
                node->QueryColliding( items[q], found, touching );

                for( const OBSTACLE& o : found )
                {
                    const bool trackOnTrack = o.m_item->Net() != items[q]->Net()
                                              && o.m_item->OfKind( ITEM::SEGMENT_T )
                                              && items[q]->OfKind( ITEM::SEGMENT_T );

                    if( trackOnTrack || ( walked.Net() && o.m_item->Net() == walked.Net() )
                        || !o.m_item->Layers().Overlaps( aLayer ) || seen.count( o.m_item ) )
                    {
                        continue;
                    }

                    seen.insert( o.m_item );
                    items.push_back( o.m_item );
                }
            }

            std::stable_sort( items.begin(), items.end(),
                              [&]( const ITEM* aA, const ITEM* aB )
                              {
                                  return keyOf( aA ) < keyOf( aB );
                              } );

            for( const ITEM* item : items )
            {
                if( hulls-- <= 0 )
                {
                    stuck = true;
                    break;
                }

                SHAPE_LINE_CHAIN path;
                walked.Line().Simplify2();

                if( !walked.Walkaround( hullOf( item, walked.Width(), walked ), path, cw ) )
                {
                    stuck = true;
                    break;
                }

                walked.SetShape( path );
            }

            // Far longer than it started: there is no short way round
            if( walked.CLine().Length() > m_fanParams.m_walkLength * initial )
                stuck = true;
        }

        if( !done && !stuck && !nearest( walked ) )
            done = true;

        if( !done || walked.CLine().PointCount() < 2
            || walked.CLine().CPoint( 0 ) != aPath.CPoint( 0 )
            || walked.CLine().CLastPoint() != aPath.CLastPoint() )
        {
            continue;
        }

        // Shortcuts across the walked path where a straight segment is clear, greedily from its
        // start, at most BRAID_FAN_PARAMS::m_walkShortcuts tries (PNS's OPTIMIZER merges every
        // pair it can, each try a collision search with fresh clearances: on a long walk that
        // was most of a frame)
        walked.ClearLinks();
        walked.Line().Simplify();

        {
            const SHAPE_LINE_CHAIN pts = walked.CLine();
            const int              n = pts.PointCount();
            int                    tries = std::max( 0, m_fanParams.m_walkShortcuts );
            SHAPE_LINE_CHAIN       cut;

            auto straight =
                    [&]( int aI, int aJ )
                    {
                        SEGMENT s( SEG( pts.CPoint( aI ), pts.CPoint( aJ ) ), walked.Net() );
                        s.SetWidth( walked.Width() );
                        s.SetLayer( aLayer );
                        return !node->CheckColliding( &s, opts ).has_value();
                    };

            cut.Append( pts.CPoint( 0 ) );

            for( int i = 0; i + 1 < n; )
            {
                int next = i + 1;

                for( int j = n - 1; j > i + 1 && tries > 0; j-- )
                {
                    tries--;

                    if( straight( i, j ) )
                    {
                        next = j;
                        break;
                    }
                }

                cut.Append( pts.CPoint( next ) );
                i = next;
            }

            walked.SetShape( cut );
        }

        if( node->CheckColliding( &walked ) )
            continue;

        if( !best || walked.CLine().Length() < best->CLine().Length() )
            best = walked;
    }

    BRAID_TRACE( wxT( "  fan walk net #%d on %s: %s" ), aNet, LayerName( aLayer ),
                 best ? wxString::Format( wxT( "%d points" ), best->PointCount() )
                      : wxString( wxT( "stuck" ) ) );

    SHAPE_LINE_CHAIN out = best ? best->CLine() : SHAPE_LINE_CHAIN();

    // The branch's items die with it, and the resolver cached their clearances by address
    if( resolver )
    {
        resolver->ClearCacheForItems( added );
        resolver->ClearTemporaryCaches();
    }

    return out;
}


void BRAID_PLACER::countCollisions() const
{
    m_collisions.clear();

    if( !m_bundle || !m_world )
        return;

    // A scratch branch holding the whole bundle, so pieces of different bundle nets see each
    // other as well as the board
    std::unique_ptr<NODE> scratch( m_world->Branch() );

    const int             front = m_bundleLayers.m_front;
    const PNS_LAYER_RANGE viaLayers = m_bundleLayers.m_viaLayers;
    const VIATYPE         viaType = m_bundleLayers.m_viaType;

    std::vector<std::pair<ITEM*, bool>> added;

    for( const BRAID_BUNDLE::RUN& run : m_bundle->Runs() )
    {
        NET_HANDLE net = m_bundleNets[run.m_net];

        for( size_t i = 0; i < run.m_pieces.size(); i++ )
        {
            const BRAID_BUNDLE::PIECE& piece = run.m_pieces[i];

            if( piece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
            {
                std::unique_ptr<VIA> via = std::make_unique<VIA>( piece.m_pos, viaLayers,
                                                                  m_viaDiameter, m_viaDrill, net,
                                                                  viaType );
                added.emplace_back( via.get(), !piece.m_fan );
                scratch->Add( std::move( via ) );
                continue;
            }

            const SHAPE_LINE_CHAIN& line = piece.m_line;

            // The copper as committed: its straight segments and its arcs (BRAID_FAN_PARAMS::
            // m_arcs), each arc whole
            for( int k = 0; k < line.SegmentCount(); k++ )
            {
                if( line.IsArcSegment( k ) )
                    continue;

                std::unique_ptr<SEGMENT> item = std::make_unique<SEGMENT>( line.CSegment( k ), net );
                item->SetWidth( NetTrackWidth( net ) );
                item->SetLayer( piece.m_layer );

                ITEM* raw = item.get();

                if( scratch->Add( std::move( item ) ) )
                    added.emplace_back( raw, !piece.m_fan );
            }

            for( size_t k = 0; k < line.ArcCount(); k++ )
            {
                std::unique_ptr<ARC> item = std::make_unique<ARC>( line.Arc( k ), net );
                item->SetWidth( NetTrackWidth( net ) );
                item->SetLayer( piece.m_layer );

                ITEM* raw = item.get();

                if( scratch->Add( std::move( item ) ) )
                    added.emplace_back( raw, !piece.m_fan );
            }
        }
    }

    std::set<const ITEM*> fanPieces;

    // Candidates too far off for any clearance are passed over: the same obstacles, found sooner
    COLLISION_SEARCH_OPTIONS opts;
    const int                reach = scratch->GetMaxClearance() + 2;

    if( m_shortCuts )
    {
        opts.m_filter =
                [reach]( const ITEM* aCandidate, const ITEM* aItem )
                {
                    return mayCollide( aCandidate, aItem, reach );
                };
    }

    for( const auto& [item, body] : added )
    {
        if( !body )
            fanPieces.insert( item );
    }

    for( const auto& [item, body] : added )
    {
        NODE::OBSTACLES obstacles;

        if( scratch->QueryColliding( item, obstacles, opts ) == 0 )
            continue;

        // A body piece is blamed as a body collision only for what it hits besides the fan
        // pieces: those carry the collision themselves
        // The obstacles come ordered by address: the one blamed is chosen by what it is and
        // where, so the same bundle always reports the same collision
        const ITEM* hit = nullptr;

        auto keyOf =
                []( const ITEM* aItem )
                {
                    const BOX2I box = aItem->Shape( aItem->Layer() )
                                              ? aItem->Shape( aItem->Layer() )->BBox()
                                              : BOX2I();

                    return std::make_tuple( (int) aItem->Kind(), aItem->Layers().Start(),
                                            aItem->Layers().End(), box.GetX(), box.GetY(),
                                            box.GetWidth(), box.GetHeight(),
                                            aItem->Parent() == nullptr );
                };

        for( const OBSTACLE& obstacle : obstacles )
        {
            const bool fan = fanPieces.count( obstacle.m_item ) > 0;

            if( !hit || ( fanPieces.count( hit ) && !fan )
                || ( fanPieces.count( hit ) == (size_t) fan
                     && keyOf( obstacle.m_item ) < keyOf( hit ) ) )
            {
                hit = obstacle.m_item;
            }
        }

        COLLISION collision;
        collision.m_body = body && !fanPieces.count( hit );
        collision.m_fan = !body;
        collision.m_net = item->Net();
        collision.m_kind = item->Kind();
        collision.m_layer = item->Layer();
        collision.m_obstacleKind = hit ? hit->Kind() : ITEM::INVALID_T;
        collision.m_obstacleNet = hit ? hit->Net() : nullptr;
        collision.m_obstacleParent = hit ? hit->Parent() : nullptr;
        collision.m_obstacleLayers = hit ? hit->Layers() : PNS_LAYER_RANGE();

        if( item->Kind() == ITEM::VIA_T )
        {
            VECTOR2I pos = static_cast<VIA*>( item )->Pos();
            collision.m_seg = SEG( pos, pos );
        }
        else if( item->Kind() == ITEM::ARC_T )
        {
            const SHAPE_ARC* arc = static_cast<const SHAPE_ARC*>( static_cast<ARC*>( item )->Shape( -1 ) );
            collision.m_seg = SEG( arc->GetP0(), arc->GetP1() );
        }
        else
        {
            collision.m_seg = static_cast<SEGMENT*>( item )->Seg();
        }

        m_collisions.push_back( collision );

        // Everything drawn that collides is marked, fans included
        {
            const bool via = item->Kind() == ITEM::VIA_T;
            LINE       mark;

            mark.SetNet( item->Net() );
            mark.SetLayer( via ? front : item->Layer() );
            mark.SetWidth( via ? m_viaDiameter + 2 * m_clearance : m_width + 2 * m_clearance );
            mark.SetShape( SHAPE_LINE_CHAIN( std::vector<VECTOR2I>{ collision.m_seg.A, collision.m_seg.B } ) );
            mark.Mark( MK_VIOLATION );
            m_marks.push_back( mark );
        }
    }

    // The scratch node owns these items, so the resolver cached their clearances by address.
    // They die with the scratch node and the next count reuses the addresses: forget them, or
    // a later count reads another pair's clearance (phantom and missed collisions).
    if( RULE_RESOLVER* resolver = Router()->GetRuleResolver() )
    {
        std::vector<const ITEM*> items;

        for( const auto& [item, body] : added )
        {
            items.push_back( item );

            // A via's hole is an item of its own, cached by its own address
            if( item->Kind() == ITEM::VIA_T && static_cast<VIA*>( item )->Hole() )
                items.push_back( static_cast<VIA*>( item )->Hole() );
        }

        resolver->ClearCacheForItems( items );
    }
}


bool BRAID_PLACER::commitBundle( bool aWithHead )
{
    buildBundle( aWithHead );

    if( !m_bundle )
    {
        AbortPlacement();
        return false;
    }

    // Copper through what it would hit is not committed: the user moves the spine clear first
    if( !CommitRefusal().IsEmpty() )
        return false;

    m_world->KillChildren();
    m_branch = m_world->Branch();

    const PNS_LAYER_RANGE viaLayers = m_bundleLayers.m_viaLayers;
    const VIATYPE         viaType = m_bundleLayers.m_viaType;

    BRAID_TRACE( wxT( "commit: %d nets, %d vias, %s" ), (int) m_bundle->Runs().size(),
                 m_bundle->ViaCount(), LayerPairText() );

    for( const BRAID_BUNDLE::RUN& run : m_bundle->Runs() )
    {
        NET_HANDLE net = m_bundleNets[run.m_net];

        // (hero finding 7) A net left out is not committed: no dead-end stub, it stays ratsnest
        if( !m_commitLeftOut && !RunConnects( run ) )
        {
            BRAID_TRACE( wxT( "commit: net #%d left out, not committed" ), run.m_net );
            continue;
        }

        for( const BRAID_BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
            {
                m_branch->Add( std::make_unique<VIA>( piece.m_pos, viaLayers, m_viaDiameter,
                                                      m_viaDrill, net, viaType ) );
                continue;
            }

            if( piece.m_line.SegmentCount() < 1 )
                continue;

            LINE line;
            line.SetNet( net );
            line.SetLayer( piece.m_layer );
            line.SetWidth( NetTrackWidth( net ) );
            line.SetShape( piece.m_line );
            m_branch->Add( line );
        }
    }

    // One commit, so one undo step, for every net, track and via
    Router()->CommitRouting( m_branch );

    m_branch = nullptr;
    m_idle = true;
    m_editing = false;
    return true;
}


bool BRAID_PLACER::BeginEditing()
{
    if( m_idle || !IsBundle() || m_spine.size() < 2 )
        return false;

    m_editing = true;
    m_head = m_spine.back();
    rebuildBranch();

    // Nothing to edit without a bundle (no net has another pad to reach)
    if( !m_bundle )
    {
        EndEditing();
        return false;
    }

    resetHistory();
    return true;
}


BRAID_PLACER::EDITS BRAID_PLACER::Edits() const
{
    EDITS edits;
    edits.m_spine = m_spine;
    edits.m_nudges = m_stageNudges;
    edits.m_groups = m_groups;
    edits.m_other = m_otherChosen;
    edits.m_peelNudges = m_peelNudges;
    edits.m_peelToEnd = m_peelToEnd;
    edits.m_layerChange = m_layerChange;
    edits.m_detourHints = m_detourHints;
    return edits;
}


bool BRAID_PLACER::BeginEditingWith( const EDITS& aEdits )
{
    if( m_idle || m_editing || !IsBundle() || aEdits.m_spine.size() < 2 )
        return false;

    m_spine = aEdits.m_spine;
    m_head = m_spine.back();
    m_stageNudges = aEdits.m_nudges;
    m_groups = aEdits.m_groups;
    m_otherChosen = aEdits.m_other;
    m_peelNudges = aEdits.m_peelNudges;
    m_peelToEnd = aEdits.m_peelToEnd;
    m_layerChange = aEdits.m_layerChange;
    m_detourHints = aEdits.m_detourHints;
    applySizes();

    // Nothing on show before (a bundle there would lend its detours instead of the hints)
    m_bundle.reset();
    m_bundleLines.clear();

    return BeginEditing();
}


std::vector<ITEM*> BRAID_PLACER::BundlePadItems() const
{
    std::vector<ITEM*> items;

    for( const BUNDLE_PAD& pad : m_bundlePads )
        items.push_back( pad.m_item );

    return items;
}


void BRAID_PLACER::EndEditing()
{
    if( !m_editing )
        return;

    m_editing = false;
    m_head = m_spine.back();
    m_undo.clear();
    m_redo.clear();
    m_stepOpen = false;

    if( !m_idle )
        rebuildBranch();
}


bool BRAID_PLACER::MoveSpineVertex( int aIndex, const VECTOR2I& aPos )
{
    if( !IsEditing() || aIndex < 0 || aIndex >= (int) m_spine.size() )
        return false;

    if( m_spine[aIndex] != aPos )
    {
        m_spine[aIndex] = aPos;
        rebuildBranch();
        editDone();
    }

    return true;
}


bool BRAID_PLACER::SetSpine( const std::vector<VECTOR2I>& aSpine )
{
    if( !IsEditing() || aSpine.size() < 2 )
        return false;

    if( m_spine != aSpine )
    {
        m_spine = aSpine;
        m_head = m_spine.back();
        rebuildBranch();
        editDone();
    }

    return true;
}


bool BRAID_PLACER::SpineFootAt( const VECTOR2I& aP, int aReach, int& aSegment,
                                VECTOR2I& aFoot ) const
{
    if( !IsEditing() || m_spine.size() < 2 )
        return false;

    // On the bundle: near its rounded spine, or near the drawn one
    double nearBundle = std::numeric_limits<double>::max();

    if( m_bundle )
        m_bundle->ArclengthAt( aP, &nearBundle );

    int    segment = -1;
    double nearSpine = std::numeric_limits<double>::max();

    for( size_t i = 0; i + 1 < m_spine.size(); i++ )
    {
        double d = SEG( m_spine[i], m_spine[i + 1] ).Distance( aP );

        if( d < nearSpine )
        {
            nearSpine = d;
            segment = (int) i;
        }
    }

    if( segment < 0 || std::min( nearBundle, nearSpine ) > aReach )
        return false;

    aSegment = segment;
    aFoot = SEG( m_spine[segment], m_spine[segment + 1] ).NearestPoint( aP );
    return true;
}


int BRAID_PLACER::InsertSpineVertex( const VECTOR2I& aP, int aReach )
{
    int      segment = -1;
    VECTOR2I foot;

    if( !SpineFootAt( aP, aReach, segment, foot ) )
        return -1;

    for( int end : { segment, segment + 1 } )
    {
        if( ( m_spine[end] - foot ).EuclideanNorm() <= 1 )
            return end;
    }

    m_spine.insert( m_spine.begin() + segment + 1, foot );
    rebuildBranch();
    editDone();
    return segment + 1;
}


bool BRAID_PLACER::RemoveSpineVertex( int aIndex )
{
    if( !IsEditing() || m_spine.size() <= 2 || aIndex < 0 || aIndex >= (int) m_spine.size() )
        return false;

    m_spine.erase( m_spine.begin() + aIndex );
    m_head = m_spine.back();
    rebuildBranch();
    editDone();
    return true;
}


bool BRAID_PLACER::NudgeStage( int aStage, double aOffset )
{
    if( !IsEditing() || !m_bundle || aStage < 0 || aStage >= m_bundle->Plan()->StageCount() )
        return false;

    if( (int) m_stageNudges.size() <= aStage )
        m_stageNudges.resize( aStage + 1, 0.0 );

    if( m_stageNudges[aStage] != aOffset )
    {
        m_stageNudges[aStage] = aOffset;
        rebuildBranch();
        editDone();
    }

    return true;
}


BRAID_PLACER::EDIT_STATE BRAID_PLACER::editState() const
{
    EDIT_STATE state;
    state.m_spine = m_spine;
    state.m_nudges = m_stageNudges;
    state.m_groups = m_groups;
    state.m_other = m_otherChosen;
    state.m_laneGap = m_laneGap;
    state.m_width = m_widthAsked;
    state.m_viaDiameter = m_viaDiameterAsked;
    state.m_viaDrill = m_viaDrillAsked;
    state.m_rampSlope = m_rampSlopeAsked;
    state.m_uniform = m_uniformPitch;
    state.m_fan = m_fanParams;
    state.m_minBendRadius = m_minBendRadius;
    state.m_crossingSlope = m_crossingSlopeAsked;
    state.m_crossingLead = m_crossingLead;
    state.m_peelOffs = m_peelOffs;
    state.m_narrowing = m_narrowing;
    state.m_peelLength = m_peelLength;
    state.m_destReach = m_destReach;
    state.m_peelNudges = m_peelNudges;
    state.m_peelToEnd = m_peelToEnd;
    state.m_throughOnly = m_throughOnlyAsked;
    state.m_layerChange = m_layerChange;
    state.m_rowAlongside = m_rowAlongside;
    state.m_rowPads = m_rowPads;
    state.m_rowAngle = m_rowAngle;
    state.m_shown = copyShown();
    return state;
}


bool BRAID_PLACER::sameEdit( const EDIT_STATE& aState ) const
{
    // Trailing zero nudges ask for nothing
    auto trimmed =
            []( std::vector<double> aNudges )
            {
                while( !aNudges.empty() && aNudges.back() == 0.0 )
                    aNudges.pop_back();

                return aNudges;
            };

    return aState.m_spine == m_spine && trimmed( aState.m_nudges ) == trimmed( m_stageNudges )
           && aState.m_groups == m_groups && aState.m_other == m_otherChosen
           && aState.m_laneGap == m_laneGap && aState.m_width == m_widthAsked
           && aState.m_viaDiameter == m_viaDiameterAsked && aState.m_viaDrill == m_viaDrillAsked
           && aState.m_rampSlope == m_rampSlopeAsked && aState.m_uniform == m_uniformPitch
           && sameFan( aState.m_fan, m_fanParams ) && aState.m_minBendRadius == m_minBendRadius
           && aState.m_crossingSlope == m_crossingSlopeAsked
           && aState.m_crossingLead == m_crossingLead && aState.m_peelOffs == m_peelOffs
           && aState.m_narrowing == m_narrowing && aState.m_peelLength == m_peelLength
           && aState.m_destReach == m_destReach && aState.m_peelNudges == m_peelNudges
           && aState.m_peelToEnd == m_peelToEnd
           && aState.m_throughOnly == m_throughOnlyAsked
           && aState.m_layerChange == m_layerChange
           && aState.m_rowAlongside == m_rowAlongside && aState.m_rowPads == m_rowPads
           && aState.m_rowAngle == m_rowAngle;
}


void BRAID_PLACER::restoreEdit( const EDIT_STATE& aState )
{
    m_spine = aState.m_spine;
    m_head = m_spine.back();
    m_stageNudges = aState.m_nudges;
    m_groups = aState.m_groups;
    m_otherChosen = aState.m_other;
    m_laneGap = aState.m_laneGap;
    m_widthAsked = aState.m_width;
    m_viaDiameterAsked = aState.m_viaDiameter;
    m_viaDrillAsked = aState.m_viaDrill;
    m_rampSlopeAsked = aState.m_rampSlope;
    m_uniformPitch = aState.m_uniform;
    m_fanParams = aState.m_fan;
    m_minBendRadius = aState.m_minBendRadius;
    m_crossingSlopeAsked = aState.m_crossingSlope;
    m_crossingLead = aState.m_crossingLead;
    m_peelOffs = aState.m_peelOffs;
    m_narrowing = aState.m_narrowing;
    m_peelLength = aState.m_peelLength;
    m_destReach = aState.m_destReach;
    m_peelNudges = aState.m_peelNudges;
    m_peelToEnd = aState.m_peelToEnd;
    m_throughOnlyAsked = aState.m_throughOnly;
    m_layerChange = aState.m_layerChange;
    m_rowAlongside = aState.m_rowAlongside;
    m_rowPads = aState.m_rowPads;
    m_rowAngle = aState.m_rowAngle;
    applySizes();

    // The very bundle it showed: no rebuild, so the same detours and the same vias
    putShown( aState.m_shown );
}


void BRAID_PLACER::resetHistory()
{
    m_undo.clear();
    m_redo.clear();
    m_stepOpen = false;
    m_editBase = editState();
}


bool BRAID_PLACER::checkpoint()
{
    if( sameEdit( m_editBase ) )
        return false;

    m_undo.push_back( std::move( m_editBase ) );
    m_redo.clear();
    m_editBase = editState();
    return true;
}


void BRAID_PLACER::editDone()
{
    if( IsEditing() && !m_stepOpen && !IsRegrouping() )
        checkpoint();
}


bool BRAID_PLACER::BeginEditStep()
{
    if( !IsEditing() || m_stepOpen )
        return false;

    m_stepOpen = true;
    return true;
}


bool BRAID_PLACER::EndEditStep()
{
    if( !m_stepOpen )
        return false;

    m_stepOpen = false;
    return IsEditing() && checkpoint();
}


void BRAID_PLACER::CancelEditStep()
{
    if( IsRegrouping() )
        EndRegroup( false );

    if( m_stepOpen && IsEditing() && !sameEdit( m_editBase ) )
        restoreEdit( m_editBase );

    m_stepOpen = false;
}


bool BRAID_PLACER::UndoEdit()
{
    if( !IsEditing() || m_stepOpen || IsRegrouping() || m_undo.empty() )
        return false;

    m_redo.push_back( std::move( m_editBase ) );
    m_editBase = std::move( m_undo.back() );
    m_undo.pop_back();
    restoreEdit( m_editBase );
    return true;
}


bool BRAID_PLACER::RedoEdit()
{
    if( !IsEditing() || m_stepOpen || IsRegrouping() || m_redo.empty() )
        return false;

    m_undo.push_back( std::move( m_editBase ) );
    m_editBase = std::move( m_redo.back() );
    m_redo.pop_back();
    restoreEdit( m_editBase );
    return true;
}


BRAID_PLACER::SHOWN BRAID_PLACER::takeShown()
{
    SHOWN shown;
    shown.m_bundle = std::move( m_bundle );
    shown.m_layers = m_bundleLayers;
    shown.m_nets = std::move( m_bundleNets );
    shown.m_lines = std::move( m_bundleLines );
    shown.m_marks = std::move( m_marks );
    shown.m_collisions = std::move( m_collisions );
    shown.m_counted = m_collisionsCounted;
    shown.m_lastCollisions = m_lastCollisions;
    shown.m_stale = m_bundleStale;
    shown.m_bundleMs = m_bundleMs;
    shown.m_collisionMs = m_collisionMs;
    shown.m_dests = std::move( m_dests );
    shown.m_notReached = std::move( m_notReached );

    m_bundle.reset();
    m_dests.clear();
    m_notReached.clear();
    m_bundleNets.clear();
    m_bundleLines.clear();
    m_marks.clear();
    m_collisions.clear();
    m_collisionsCounted = false;
    m_bundleStale = false;
    return shown;
}


BRAID_PLACER::SHOWN BRAID_PLACER::copyShown() const
{
    SHOWN shown;
    shown.m_bundle = m_bundle;
    shown.m_layers = m_bundleLayers;
    shown.m_nets = m_bundleNets;
    shown.m_lines = m_bundleLines;
    shown.m_marks = m_marks;
    shown.m_collisions = m_collisions;
    shown.m_counted = m_collisionsCounted;
    shown.m_lastCollisions = m_lastCollisions;
    shown.m_stale = m_bundleStale;
    shown.m_bundleMs = m_bundleMs;
    shown.m_collisionMs = m_collisionMs;
    shown.m_dests = m_dests;
    shown.m_notReached = m_notReached;
    return shown;
}


void BRAID_PLACER::putShown( SHOWN aShown )
{
    m_regroupHandlesValid = false;
    m_bundle = std::move( aShown.m_bundle );
    m_bundleLayers = std::move( aShown.m_layers );
    m_bundleNets = std::move( aShown.m_nets );
    m_bundleLines = std::move( aShown.m_lines );
    m_marks = std::move( aShown.m_marks );
    m_collisions = std::move( aShown.m_collisions );
    m_collisionsCounted = aShown.m_counted;
    m_lastCollisions = aShown.m_lastCollisions;
    m_bundleStale = aShown.m_stale;
    m_bundleMs = aShown.m_bundleMs;
    m_collisionMs = aShown.m_collisionMs;
    m_dests = std::move( aShown.m_dests );
    m_notReached = std::move( aShown.m_notReached );
}


std::vector<BRAID_PLACER::REGROUP_HANDLE> BRAID_PLACER::RegroupHandles()
{
    if( IsRegrouping() || !IsEditing() || !m_bundle || m_bundleStale || !m_bundle->Plan() )
        return {};

    if( m_regroupHandlesValid )
        return m_regroupHandles;

    std::vector<REGROUP_HANDLE> handles;

    // Which diving nets have somewhere open to go.  The plan's legal regroupings are cheap and
    // rule most out; the rest are built (and dropped again) to see whether they are open.
    // Each build swaps what is on show out and back, which marks the answer stale: it is
    // made valid once, at the end.
    const std::shared_ptr<BRAID_BUNDLE> bundle = m_bundle;
    const std::vector<NET_HANDLE>       nets = m_bundleNets;

    for( const BRAID_BUNDLE::RUN& run : bundle->Runs() )
    {
        REGROUP_HANDLE handle;
        double         s = 0.0;

        if( !bundle->Plan()->Dives( run.m_net ) || !bundle->DiveAt( run.m_net, handle.m_pos, s ) )
            continue;

        if( bundle->Plan()->Regroupings( run.m_net ).size() < 2 )
            continue;

        handle.m_net = nets[run.m_net];

        if( !BeginRegroup( handle.m_net ) )
            continue;

        bool open = false;

        for( size_t i = 1; i < m_regroupOptions.size(); i++ )
            open |= m_regroupOptions[i].m_available;

        EndRegroup( false );

        if( open )
            handles.push_back( handle );
    }

    m_regroupHandles = handles;
    m_regroupHandlesValid = true;
    return handles;
}


std::vector<double> BRAID_PLACER::remapNudges( const std::vector<std::vector<int>>& aGroups,
                                               int aNet ) const
{
    std::vector<double> nudges;

    if( !m_bundle || !m_bundle->Plan() )
        return nudges;

    const BRAID_PLAN& before = *m_bundle->Plan();
    BRAID_PLAN        after( before.StartOrder(), before.TargetOrder(), {}, aGroups );

    auto others =
            [aNet]( const std::vector<int>& aGroup )
            {
                std::set<int> nets( aGroup.begin(), aGroup.end() );
                nets.erase( aNet );
                return nets;
            };

    bool any = false;

    for( int k = 0; k < after.StageCount(); k++ )
    {
        std::set<int> mine = others( after.StageNets( k ) );
        double        nudge = 0.0;

        for( int j = 0; j < before.StageCount() && !mine.empty(); j++ )
        {
            if( others( before.StageNets( j ) ) == mine )
            {
                nudge = j < (int) m_stageNudges.size() ? m_stageNudges[j] : 0.0;
                break;
            }
        }

        any |= nudge != 0.0;
        nudges.push_back( nudge );
    }

    if( !any )
        nudges.clear();

    return nudges;
}


bool BRAID_PLACER::BeginRegroup( NET_HANDLE aNet )
{
    using CLOCK = std::chrono::steady_clock;

    m_regroupOptions.clear();
    m_regroupShown.clear();
    m_regroupChosen = -1;

    if( !IsEditing() || !m_bundle || m_bundleStale || !m_bundle->Plan() )
        return false;

    auto it = std::find( m_bundleNets.begin(), m_bundleNets.end(), aNet );

    if( it == m_bundleNets.end() )
        return false;

    CLOCK::time_point t0 = CLOCK::now();

    const int net = (int) ( it - m_bundleNets.begin() );

    m_regroupNet = aNet;
    m_regroupGroupsBefore = m_groups;
    m_regroupNudgesBefore = m_stageNudges;
    m_regroupHover = -1;

    // Problems the bundle has now: an option is not refused for what it cannot help
    std::set<BRAID_BUNDLE::PROBLEM_KIND> problemsNow;

    for( const BRAID_BUNDLE::PROBLEM& problem : m_bundle->Problems() )
        problemsNow.insert( problem.m_kind );

    auto divesIn =
            [&]( const BRAID_BUNDLE& aBundle )
            {
                VECTOR2I pos;
                double   s = 0.0;

                return aBundle.Plan()->Dives( net ) && aBundle.DiveAt( net, pos, s );
            };

    // The stage of the bundle on show where group aGroup (an index into its plan's groups)
    // dives: a drop target
    auto stageOf =
            [&]( const BRAID_PLAN& aPlan, int aGroup )
            {
                const std::vector<int>& order = aPlan.StageOrder();
                auto                    it = std::find( order.begin(), order.end(), aGroup );

                return it == order.end() ? -1 : (int) ( it - order.begin() );
            };

    // The bundle nets, while what is on show is taken out to build the options
    const std::vector<NET_HANDLE> bundleNets = m_bundleNets;

    auto toHandles =
            [&]( const std::vector<std::vector<int>>& aGroups )
            {
                std::vector<std::vector<NET_HANDLE>> groups;

                for( const std::vector<int>& g : aGroups )
                {
                    std::vector<NET_HANDLE> nets;

                    for( int n : g )
                        nets.push_back( bundleNets[n] );

                    groups.push_back( std::move( nets ) );
                }

                return groups;
            };
    SHOWN                         current = takeShown();
    const BRAID_PLAN&             plan = *current.m_bundle->Plan();

    for( const BRAID_PLAN::REGROUP& regroup : plan.Regroupings( net ) )
    {
        REGROUP_OPTION option;
        option.m_regroup = regroup;

        if( regroup.m_kind == BRAID_PLAN::REGROUP_KIND::JOIN )
            option.m_stage = stageOf( plan, regroup.m_group );

        if( regroup.m_kind == BRAID_PLAN::REGROUP_KIND::CURRENT )
        {
            // The bundle on show, as it is; its target is the net's own stage
            for( int k = 0; k < plan.StageCount(); k++ )
            {
                const std::vector<int>& nets = plan.StageNets( k );

                if( std::find( nets.begin(), nets.end(), net ) != nets.end() )
                    option.m_stage = k;
            }

            putShown( std::move( current ) );

            option.m_nudges = m_stageNudges;
            option.m_dives = divesIn( *m_bundle );
            option.m_vias = m_bundle->ViaCount();
            option.m_stages = (int) m_bundle->Windows().size();
            option.m_fits = m_bundle->Fits();
            option.m_bodyCollisions = BodyCollisions();
            option.m_available = true;

            current = takeShown();
            m_regroupShown.push_back( current );
            m_regroupOptions.push_back( std::move( option ) );
            continue;
        }

        CLOCK::time_point o0 = CLOCK::now();

        m_bundle = current.m_bundle;    // what the nudges are remapped from
        option.m_nudges = remapNudges( regroup.m_groups, net );
        m_bundle.reset();

        m_groups = toHandles( regroup.m_groups );
        m_stageNudges = option.m_nudges;

        buildBundle( false );

        if( !m_bundle || m_bundleNets != bundleNets )
        {
            option.m_why = _( "the bundle cannot be built that way" );
        }
        else
        {
            option.m_dives = divesIn( *m_bundle );
            option.m_vias = m_bundle->ViaCount();
            option.m_stages = (int) m_bundle->Windows().size();
            option.m_fits = m_bundle->Fits();
            option.m_bodyCollisions = BodyCollisions();

            bool worse = false;

            for( const BRAID_BUNDLE::PROBLEM& problem : m_bundle->Problems() )
                worse |= !problemsNow.count( problem.m_kind );

            if( !m_bundle->Plan()->UsesHandMadeGroups() )
                option.m_why = _( "the nets would cross on one layer" );
            else if( option.m_bodyCollisions > 0 )
                option.m_why = _( "the bundle would hit copper on the board" );
            else if( worse )
                option.m_why = _( "the stages would not fit on the spine" );
            else if( option.m_dives != ( regroup.m_kind != BRAID_PLAN::REGROUP_KIND::SURFACE ) )
                option.m_why = _( "no room for its vias" );
        }

        option.m_available = option.m_why.IsEmpty();
        option.m_ms = std::chrono::duration<double, std::milli>( CLOCK::now() - o0 ).count();

        m_regroupShown.push_back( takeShown() );
        m_regroupOptions.push_back( std::move( option ) );
    }

    // Back to the bundle on show, the current option chosen
    putShown( std::move( current ) );
    m_groups = m_regroupGroupsBefore;
    m_stageNudges = m_regroupNudgesBefore;
    m_regroupChosen = 0;

    m_regroupMs = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();
    return !m_regroupOptions.empty();
}


int BRAID_PLACER::RegroupNetIndex() const
{
    if( !IsRegrouping() )
        return -1;

    const std::vector<NET_HANDLE>& nets = m_regroupShown.front().m_nets;
    auto                           it = std::find( nets.begin(), nets.end(), m_regroupNet );

    return it == nets.end() ? -1 : (int) ( it - nets.begin() );
}


const BRAID_BUNDLE* BRAID_PLACER::RegroupBase() const
{
    return IsRegrouping() ? m_regroupShown.front().m_bundle.get() : nullptr;
}


int BRAID_PLACER::RegroupAt( const VECTOR2I& aP, int aReach ) const
{
    const BRAID_BUNDLE* base = RegroupBase();

    if( !base )
        return -1;

    auto find =
            [&]( BRAID_PLAN::REGROUP_KIND aKind, int aStage )
            {
                for( int i = 0; i < (int) m_regroupOptions.size(); i++ )
                {
                    const REGROUP_OPTION& option = m_regroupOptions[i];

                    if( option.m_regroup.m_kind == aKind
                        && ( aStage < 0 || option.m_stage == aStage ) )
                    {
                        return i;
                    }
                }

                return -1;
            };

    double dist = 0.0;
    double s = base->ArclengthAt( aP, &dist );

    // Off the bundle, sideways or past an end: the net stays on the front layer
    if( dist > aReach )
        return find( BRAID_PLAN::REGROUP_KIND::SURFACE, -1 );

    // Over a stage: that stage, joined, or the net's own (as it is)
    for( const BRAID_BUNDLE::WINDOW& w : base->Windows() )
    {
        if( s < w.m_s0 || s > w.m_s1 )
            continue;

        int join = find( BRAID_PLAN::REGROUP_KIND::JOIN, w.m_stage );

        return join >= 0 ? join : find( BRAID_PLAN::REGROUP_KIND::CURRENT, w.m_stage );
    }

    // Open bundle: a stage of its own
    return find( BRAID_PLAN::REGROUP_KIND::ALONE, -1 );
}


bool BRAID_PLACER::RegroupDropPoint( int aIndex, int aReach, VECTOR2I& aP ) const
{
    const BRAID_BUNDLE* base = RegroupBase();

    if( !base || aIndex < 0 || aIndex >= (int) m_regroupOptions.size() )
        return false;

    const REGROUP_OPTION& option = m_regroupOptions[aIndex];
    const double          length = base->Length();

    switch( option.m_regroup.m_kind )
    {
    case BRAID_PLAN::REGROUP_KIND::CURRENT:
    case BRAID_PLAN::REGROUP_KIND::JOIN:
    {
        if( option.m_stage < 0 || option.m_stage >= (int) base->Windows().size() )
            return false;

        const BRAID_BUNDLE::WINDOW& w = base->Windows()[option.m_stage];
        aP = base->PointAt( ( w.m_s0 + w.m_s1 ) / 2.0 );
        break;
    }

    case BRAID_PLAN::REGROUP_KIND::ALONE:
    {
        // The middle of the longest stretch between stages (or the bundle's ends)
        double from = 0.0;
        double best = -1.0;
        double at = length / 2.0;

        auto gap =
                [&]( double aS0, double aS1 )
                {
                    if( aS1 - aS0 > best )
                    {
                        best = aS1 - aS0;
                        at = ( aS0 + aS1 ) / 2.0;
                    }
                };

        for( const BRAID_BUNDLE::WINDOW& w : base->Windows() )
        {
            gap( from, w.m_s0 );
            from = w.m_s1;
        }

        gap( from, length );
        aP = base->PointAt( at );
        break;
    }

    case BRAID_PLAN::REGROUP_KIND::SURFACE:
        aP = base->PointAt( length / 2.0, base->HalfWidth() + base->Pitch() + 2.0 * aReach );
        break;
    }

    return RegroupAt( aP, aReach ) == aIndex;
}


int BRAID_PLACER::DragRegroupTo( const VECTOR2I& aP, int aReach )
{
    if( !IsRegrouping() )
        return -1;

    m_regroupHover = RegroupAt( aP, aReach );

    const int target = m_regroupHover >= 0 && m_regroupOptions[m_regroupHover].m_available
                               ? m_regroupHover
                               : 0;

    ChooseRegroup( target );
    return m_regroupChosen;
}


wxString BRAID_PLACER::RegroupWords( int aIndex ) const
{
    if( aIndex < 0 || aIndex >= (int) m_regroupOptions.size() )
        return wxEmptyString;

    const REGROUP_OPTION& option = m_regroupOptions[aIndex];

    switch( option.m_regroup.m_kind )
    {
    case BRAID_PLAN::REGROUP_KIND::CURRENT: return _( "stay as is" );
    case BRAID_PLAN::REGROUP_KIND::JOIN:
        return wxString::Format( _( "join stage %d" ), option.m_stage + 1 );
    case BRAID_PLAN::REGROUP_KIND::ALONE:   return _( "dive alone (a new stage)" );
    case BRAID_PLAN::REGROUP_KIND::SURFACE:
        return wxString::Format( _( "stay on %s" ), LayerName( m_bundleLayers.m_front ) );
    }

    return wxEmptyString;
}


bool BRAID_PLACER::ChooseRegroup( int aIndex )
{
    if( aIndex < 0 || aIndex >= (int) m_regroupOptions.size()
        || !m_regroupOptions[aIndex].m_available )
    {
        return false;
    }

    if( aIndex == m_regroupChosen )
        return true;

    const REGROUP_OPTION& option = m_regroupOptions[aIndex];

    putShown( m_regroupShown[aIndex] );
    m_stageNudges = option.m_nudges;

    if( option.m_regroup.m_kind == BRAID_PLAN::REGROUP_KIND::CURRENT )
    {
        m_groups = m_regroupGroupsBefore;
    }
    else
    {
        std::vector<std::vector<NET_HANDLE>> groups;

        for( const std::vector<int>& g : option.m_regroup.m_groups )
        {
            std::vector<NET_HANDLE> nets;

            for( int n : g )
                nets.push_back( m_bundleNets[n] );

            groups.push_back( std::move( nets ) );
        }

        m_groups = std::move( groups );
    }

    m_regroupChosen = aIndex;
    return true;
}


void BRAID_PLACER::EndRegroup( bool aKeep )
{
    if( !IsRegrouping() )
        return;

    if( !aKeep )
        ChooseRegroup( 0 );

    m_regroupOptions.clear();
    m_regroupShown.clear();
    m_regroupChosen = -1;
    m_regroupHover = -1;

    if( aKeep )
        editDone();
}


bool BRAID_PLACER::UsesHandMadeGroups() const
{
    return m_groups && m_bundle && m_bundle->Plan() && m_bundle->Plan()->UsesHandMadeGroups();
}


bool BRAID_PLACER::HandMadeGroupsDropped() const
{
    return m_groups && m_bundle && m_bundle->Plan() && !m_bundle->Plan()->UsesHandMadeGroups();
}


wxString BRAID_PLACER::PlanText() const
{
    if( !m_bundle || !m_bundle->Plan() )
        return wxEmptyString;

    const BRAID_PLAN& plan = *m_bundle->Plan();

    auto name =
            [&]( int aNet )
            {
                wxString netName = Router()->GetInterface()->GetNetName( m_bundleNets[aNet] );

                return netName.IsEmpty() ? wxString::Format( wxT( "#%d" ), aNet ) : netName;
            };

    wxString text = LayerName( m_bundleLayers.m_front );

    for( int net : plan.Kept() )
        text += wxT( " " ) + name( net );

    if( plan.StageCount() > 0 )
        text += wxT( "; " ) + LayerName( m_bundleLayers.m_other );

    for( int k = 0; k < plan.StageCount(); k++ )
    {
        wxString group;

        for( int net : plan.StageNets( k ) )
            group += ( group.IsEmpty() ? wxString() : wxString( wxT( " " ) ) ) + name( net );

        text += wxT( " (" ) + group + wxT( ")" );
    }

    return text;
}


LINE BRAID_PLACER::buildLine( bool aWithHead ) const
{
    SHAPE_LINE_CHAIN chain;

    for( const VECTOR2I& p : m_spine )
        chain.Append( p );

    if( aWithHead && m_head != m_spine.back() )
        chain.Append( m_head );

    LINE line;
    line.SetNet( m_net );
    line.SetLayer( m_layer );
    line.SetWidth( m_width );
    line.SetShape( chain );
    return line;
}


void BRAID_PLACER::rebuildBranch()
{
    // The preview is the head lines drawn by the router; the branch stays empty until a
    // commit, so every frame starts from the live world
    m_world->KillChildren();
    m_branch = m_world->Branch();

    if( IsBundle() )
        buildBundle( true );
}


bool BRAID_PLACER::commitSpine( bool aWithHead )
{
    LINE line = buildLine( aWithHead );

    if( line.SegmentCount() < 1 )
    {
        AbortPlacement();
        return false;
    }

    m_world->KillChildren();
    m_branch = m_world->Branch();
    m_branch->Add( line );

    // Kept visible to ROUTER::CommitRouting, which asks HasPlacedAnything() first
    Router()->CommitRouting( m_branch );

    // NODE::Commit released the branch
    m_branch = nullptr;
    m_idle = true;
    return true;
}


// ---- Peel-offs ----


void BRAID_PLACER::peelChanged( const wxString& aWhat )
{
    BRAID_TRACE( wxT( "peel-offs: %s; %s, %s, peel length %d, reach %d" ), aWhat,
                 m_peelOffs ? wxT( "on" ) : wxT( "off" ),
                 m_narrowing == NARROWING::FIXED ? wxT( "fixed lanes" ) : wxT( "close ranks" ),
                 m_peelLength, m_destReach );

    if( !m_idle )
        rebuildBranch();

    editDone();
}


bool BRAID_PLACER::SetLayerChange( std::optional<double> aAt )
{
    if( aAt == m_layerChange )
        return false;

    m_layerChange = aAt;

    if( aAt )
        BRAID_TRACE( wxT( "layer change at %.2f mm along the spine" ), *aAt / 1e6 );
    else
        BRAID_TRACE( wxT( "no layer change" ) );

    if( !m_idle )
        rebuildBranch();

    editDone();
    return true;
}


bool BRAID_PLACER::SetPeelOffs( bool aOn )
{
    if( aOn == m_peelOffs )
        return false;

    m_peelOffs = aOn;
    peelChanged( aOn ? wxT( "nets leave along the way" ) : wxT( "every net to the end" ) );
    return true;
}


bool BRAID_PLACER::SetNarrowing( NARROWING aNarrowing )
{
    if( aNarrowing == m_narrowing )
        return false;

    m_narrowing = aNarrowing;
    peelChanged( wxT( "narrowing" ) );
    return true;
}


bool BRAID_PLACER::SetPeelLength( int aLength )
{
    aLength = std::max( aLength, 0 );

    if( aLength == m_peelLength )
        return false;

    m_peelLength = aLength;
    peelChanged( wxT( "peel length" ) );
    return true;
}


int BRAID_PLACER::PeelLength() const
{
    if( m_bundle && m_bundle->PeelsOff() )
        return KiROUND( m_bundle->PeelLength() );

    if( m_peelLength > 0 )
        return m_peelLength;

    // As the bundle's: three track pitches
    return 3 * ( m_width + std::max( m_laneGap, m_clearance ) );
}


bool BRAID_PLACER::SetDestinationReach( int aReach )
{
    aReach = std::max( aReach, 0 );

    if( aReach == m_destReach )
        return false;

    m_destReach = aReach;
    peelChanged( wxT( "destination reach" ) );
    return true;
}


bool BRAID_PLACER::SetRowAlongside( bool aOn )
{
    if( aOn == m_rowAlongside )
        return false;

    m_rowAlongside = aOn;
    peelChanged( aOn ? wxT( "rows alongside drop off by the side" )
                     : wxT( "rows alongside into the end fan" ) );
    return true;
}


bool BRAID_PLACER::SetRowPads( int aPads )
{
    aPads = std::max( aPads, 2 );

    if( aPads == m_rowPads )
        return false;

    m_rowPads = aPads;
    peelChanged( wxString::Format( wxT( "row alongside: %d pads at least" ), aPads ) );
    return true;
}


bool BRAID_PLACER::SetRowAngle( double aDegrees )
{
    if( !std::isfinite( aDegrees ) )
        return false;

    aDegrees = std::clamp( aDegrees, MIN_ROW_ANGLE, MAX_ROW_ANGLE );

    if( aDegrees == m_rowAngle )
        return false;

    m_rowAngle = aDegrees;
    peelChanged( wxString::Format( wxT( "row alongside: within %.1f degrees" ), aDegrees ) );
    return true;
}


wxString BRAID_PLACER::NetName( int aIndex ) const
{
    wxString name;

    if( aIndex >= 0 && aIndex < (int) m_bundleNets.size() )
    {
        NET_HANDLE net = m_bundleNets[aIndex];

        name = Router()->GetInterface()->GetNetName( net );

        // A board's net handles are its nets
        if( name.IsEmpty() && net )
            name = static_cast<NETINFO_ITEM*>( net )->GetNetname();
    }

    if( name.IsEmpty() )
        name = wxString::Format( wxT( "#%d" ), aIndex );

    return name;
}


bool BRAID_PLACER::SetExit( NET_HANDLE aNet, EXIT_AT aAt, double aS )
{
    int index = -1;

    for( int i = 0; i < (int) m_bundleNets.size(); i++ )
    {
        if( m_bundleNets[i] == aNet )
            index = i;
    }

    if( index < 0 || !m_bundle || m_idle )
        return false;

    const std::map<NET_HANDLE, double> nudges = m_peelNudges;
    const std::set<NET_HANDLE>         toEnd = m_peelToEnd;

    switch( aAt )
    {
    case EXIT_AT::AUTO:
        m_peelNudges.erase( aNet );
        m_peelToEnd.erase( aNet );
        break;

    case EXIT_AT::END:
        m_peelNudges.erase( aNet );
        m_peelToEnd.insert( aNet );
        break;

    case EXIT_AT::ALONG:
    {
        // Its exit moves by as much as asked; a nudge is counted from where it would go, so
        // the nudge grows by the move, and the bundle is built again until it lands (the order
        // of its side's exits, its runway and the spine's ends may hold it back)
        if( m_peelToEnd.count( aNet ) )
        {
            m_peelToEnd.erase( aNet );
            rebuildBranch();
        }

        for( int round = 0; round < 3 && m_bundle; round++ )
        {
            const BRAID_BUNDLE::EXIT* exit = m_bundle->ExitOf( index );

            if( !exit )
                break;

            if( std::abs( exit->m_s - aS ) < 1.0 )
                break;

            m_peelNudges[aNet] += aS - exit->m_s;
            rebuildBranch();
        }

        if( !m_bundle || !m_bundle->ExitOf( index ) )
        {
            m_peelNudges = nudges;
            m_peelToEnd = toEnd;
            rebuildBranch();
            return false;
        }

        break;
    }
    }

    if( nudges == m_peelNudges && toEnd == m_peelToEnd )
        return false;

    peelChanged( wxString::Format( wxT( "exit of %s" ), NetName( index ) ) );
    return true;
}


std::vector<std::pair<double, wxString>> BRAID_PLACER::ExitProblemText() const
{
    std::vector<std::pair<double, wxString>> out;

    if( !m_bundle )
        return out;

    auto names =
            [&]( const std::vector<int>& aNets )
            {
                wxString text;

                for( size_t i = 0; i < aNets.size(); i++ )
                {
                    if( i > 0 )
                        text += i + 1 == aNets.size() ? _( " and " ) : wxString( wxT( ", " ) );

                    text += NetName( aNets[i] );
                }

                return text;
            };

    for( const BRAID_EXITS::PROBLEM& p : m_bundle->ExitProblems() )
    {
        const wxString net = NetName( p.m_net );
        const wxString by = LengthText( p.m_by, 2 );

        switch( p.m_kind )
        {
        case BRAID_EXITS::PROBLEM_KIND::INSIDE:
            out.emplace_back( p.m_s,
                              wxString::Format( p.m_outside.size() == 1
                                                        ? _( "%s would have to leave from inside "
                                                             "the bundle: %s is outside it at that "
                                                             "point; move its exit later or regroup" )
                                                        : _( "%s would have to leave from inside "
                                                             "the bundle: %s are outside it at "
                                                             "that point; move its exit later or "
                                                             "regroup" ),
                                                net, names( p.m_outside ) ) );
            break;

        case BRAID_EXITS::PROBLEM_KIND::LATE:
            out.emplace_back( p.m_s,
                              wxString::Format( _( "%s would leave before its crossing is done "
                                                   "(%s short): there is no room after it; "
                                                   "lengthen the spine or regroup" ),
                                                net, by ) );
            break;

        case BRAID_EXITS::PROBLEM_KIND::CROWDED:
            out.emplace_back( p.m_s,
                              wxString::Format( _( "%s leaves too close after the net before it "
                                                   "on its side (%s short of the peel length): "
                                                   "the spine's end leaves no room; move an exit "
                                                   "earlier" ),
                                                net, by ) );
            break;

        case BRAID_EXITS::PROBLEM_KIND::PAST_END:
            out.emplace_back( p.m_s,
                              wxString::Format( _( "the last crossing ends too near the spine's "
                                                   "end (%s): lengthen the spine" ),
                                                by ) );
            break;
        }
    }

    return out;
}


wxString BRAID_PLACER::ExitText() const
{
    if( !m_bundle || !m_bundle->PeelsOff() )
        return wxEmptyString;

    wxString text;
    int      left = 0;
    int      right = 0;

    for( const BRAID_BUNDLE::EXIT& exit : m_bundle->Exits() )
    {
        ( exit.m_side == BRAID_EXITS::SIDE::LEFT ? left : right )++;

        if( !text.IsEmpty() )
            text += wxT( ", " );

        text += wxString::Format( _( "%s %s at %s" ), NetName( exit.m_net ),
                                  exit.m_side == BRAID_EXITS::SIDE::LEFT ? _( "left" ) : _( "right" ),
                                  LengthText( exit.m_s, 1 ) );

        if( exit.m_net >= 0 && exit.m_net < (int) m_dests.size() && m_dests[exit.m_net].m_pad )
            text += wxT( " " ) + wxString::Format( _( "to %s" ), padText( m_dests[exit.m_net].m_pad ) );
    }

    const int ends = (int) m_bundle->Runs().size() - left - right;

    return wxString::Format( _( "%d leave left, %d right, %d ride to the end: " ), left, right,
                             ends )
           + text;
}


std::vector<BRAID_PLACER::PEEL_HANDLE> BRAID_PLACER::PeelHandles() const
{
    std::vector<PEEL_HANDLE> out;

    if( !IsEditing() || !m_bundle || m_bundleStale || !m_bundle->PeelsOff() )
        return out;

    const BRAID_BUNDLE& bundle = *m_bundle;

    for( const BRAID_BUNDLE::EXIT& exit : bundle.Exits() )
    {
        if( exit.m_net < 0 || exit.m_net >= (int) m_bundleNets.size() )
            continue;

        PEEL_HANDLE handle;
        handle.m_net = m_bundleNets[exit.m_net];
        handle.m_index = exit.m_net;
        handle.m_s = exit.m_s;
        handle.m_side = exit.m_side;

        // Not past the exits of its side before and after it, a peel length clear of them
        handle.m_lo = 0.0;
        handle.m_hi = bundle.Length();

        for( const BRAID_BUNDLE::EXIT& other : bundle.Exits() )
        {
            if( other.m_net == exit.m_net || other.m_side != exit.m_side )
                continue;

            if( other.m_rank < exit.m_rank )
                handle.m_lo = std::max( handle.m_lo, other.m_s + bundle.PeelLength() );
            else
                handle.m_hi = std::min( handle.m_hi, other.m_s - bundle.PeelLength() );
        }

        // Just off the bundle's edge on its side, at its exit
        double lo = 0.0;
        double hi = 0.0;

        bundle.LaneOffsets( std::max( 0.0, exit.m_s - 1.0 ), lo, hi );

        const double edge = exit.m_side == BRAID_EXITS::SIDE::LEFT ? lo - bundle.TightPitch()
                                                                   : hi + bundle.TightPitch();

        handle.m_pos = bundle.PointAt( exit.m_s, edge );

        // Somewhere to go: along its stretch, or to the end (always)
        out.push_back( handle );
    }

    return out;
}


bool BRAID_PLACER::BeginPeelDrag( NET_HANDLE aNet )
{
    if( !IsEditing() || !m_bundle || IsPeelDragging() || IsRegrouping() )
        return false;

    for( const PEEL_HANDLE& handle : PeelHandles() )
    {
        if( handle.m_net != aNet )
            continue;

        m_peelDragNet = aNet;
        m_peelDragBase = m_bundle;
        m_peelDragHandle = handle;
        m_peelDragNudgesBefore = m_peelNudges;
        m_peelDragToEndBefore = m_peelToEnd;
        m_peelDragShown.clear();
        m_peelDragEnd = false;
        m_peelDragS = handle.m_s;

        // Where it would go unnudged: what a nudge is counted from
        double nudge = 0.0;

        if( auto it = m_peelNudges.find( aNet ); it != m_peelNudges.end() )
            nudge = it->second;

        m_peelDragWanted = handle.m_s - nudge;

        // The bundle on show is the spot it is at
        const double step = std::max( 1.0, PEEL_SNAP_PITCHES * m_bundle->TightPitch() );

        m_peelDragSpot = std::llround( handle.m_s / step );
        m_peelDragShown[m_peelDragSpot] = copyShown();

        BRAID_TRACE( wxT( "peel drag %s: exit at %.2f mm, may go %.2f .. %.2f mm or to the end" ),
                     NetName( handle.m_index ), handle.m_s / 1e6, handle.m_lo / 1e6,
                     handle.m_hi / 1e6 );
        return true;
    }

    return false;
}


bool BRAID_PLACER::DragPeelTo( const VECTOR2I& aP )
{
    if( !IsPeelDragging() || !m_peelDragBase )
        return false;

    const BRAID_BUNDLE& base = *m_peelDragBase;
    const double        step = std::max( 1.0, PEEL_SNAP_PITCHES * base.TightPitch() );
    const double        s = base.ArclengthAt( aP );
    const PEEL_HANDLE&  h = m_peelDragHandle;

    // At the spine's end (or beyond it): the end.  Else the legal spot nearest, never past
    // its side's exits before and after it
    const bool toEnd = s >= base.Length() - step / 2.0;

    const double    along = std::clamp( s, h.m_lo, h.m_hi );
    const long long spot = toEnd ? -1 : std::llround( along / step );

    if( spot == m_peelDragSpot )
        return false;

    m_peelDragSpot = spot;
    m_peelDragEnd = toEnd;
    m_peelDragS = toEnd ? base.Length() : spot * step;

    m_peelNudges = m_peelDragNudgesBefore;
    m_peelToEnd = m_peelDragToEndBefore;

    if( toEnd )
    {
        m_peelNudges.erase( m_peelDragNet );
        m_peelToEnd.insert( m_peelDragNet );
    }
    else
    {
        m_peelNudges[m_peelDragNet] = m_peelDragS - m_peelDragWanted;
    }

    if( auto it = m_peelDragShown.find( spot ); it != m_peelDragShown.end() )
    {
        putShown( it->second );
        m_dests = it->second.m_dests;
    }
    else
    {
        rebuildBranch();
        m_peelDragShown[spot] = copyShown();
    }

    BRAID_TRACE( wxT( "peel drag %s: %s" ), NetName( h.m_index ),
                 toEnd ? wxString( wxT( "to the end" ) )
                       : wxString::Format( wxT( "at %.2f mm" ), m_peelDragS / 1e6 ) );
    return true;
}


int BRAID_PLACER::ConnectedNets() const
{
    if( !m_bundle )
        return 0;

    int count = 0;

    for( const BRAID_BUNDLE::RUN& run : m_bundle->Runs() )
    {
        count += run.m_startFan != BRAID_BUNDLE::FAN_HOW::NONE
                 && run.m_endFan != BRAID_BUNDLE::FAN_HOW::NONE;
    }

    return count;
}


bool BRAID_PLACER::RunConnects( const BRAID_BUNDLE::RUN& aRun ) const
{
    if( !m_bundle || aRun.m_startFan == BRAID_BUNDLE::FAN_HOW::NONE
        || aRun.m_endFan == BRAID_BUNDLE::FAN_HOW::NONE )
    {
        return false;
    }

    for( const BRAID_BUNDLE::FAN_GAP& gap : m_bundle->FanGaps() )
    {
        if( gap.m_net == aRun.m_net )
            return false;
    }

    if( const BRAID_BUNDLE::EXIT* exit = m_bundle->ExitOf( aRun.m_net ) )
        return exit->m_drawn && exit->m_how != BRAID_BUNDLE::FAN_HOW::NONE;

    return true;
}


std::vector<NET_HANDLE> BRAID_PLACER::UncommittedNets() const
{
    std::vector<NET_HANDLE> nets;

    if( !m_bundle || m_commitLeftOut )
        return nets;

    for( const BRAID_BUNDLE::RUN& run : m_bundle->Runs() )
    {
        if( !RunConnects( run ) && run.m_net >= 0 && run.m_net < (int) m_bundleNets.size() )
            nets.push_back( m_bundleNets[run.m_net] );
    }

    return nets;
}


wxString BRAID_PLACER::DestinationText() const
{
    // A pad by its part and number: "U1 pad 3"
    auto where =
            []( const ITEM* aPad )
            {
                if( !aPad || !aPad->Parent() || aPad->Parent()->Type() != PCB_PAD_T )
                    return wxString( _( "a pad" ) );

                const PAD*       pad = static_cast<const PAD*>( aPad->Parent() );
                const FOOTPRINT* part = pad->GetParentFootprint();

                return wxString::Format( _( "%s pad %s" ),
                                         part ? part->GetReference() : wxString( wxT( "?" ) ),
                                         pad->GetNumber() );
            };

    wxString text;

    auto add =
            [&]( const wxString& aPhrase )
            {
                text += ( text.IsEmpty() ? wxString() : wxString( wxT( ", " ) ) ) + aPhrase;
            };

    for( int i = 0; i < (int) m_dests.size(); i++ )
    {
        const BRAID_BUNDLE::EXIT* exit = m_bundle ? m_bundle->ExitOf( i ) : nullptr;

        add( wxString::Format( _( "%s to %s%s" ), NetName( i ), where( m_dests[i].m_pad ),
                               exit                  ? wxString( _( " (along the way)" ) )
                               : m_dests[i].m_toEnd  ? wxString( _( " (sent to the end)" ) )
                               : m_dests[i].m_joined ? wxString( _( " (already joined by "
                                                                    "copper)" ) )
                                                     : wxString() ) );
    }

    for( const NOT_REACHED& far : m_notReached )
    {
        wxString name = Router()->GetInterface()->GetNetName( far.m_net );

        if( name.IsEmpty() && far.m_net )
            name = static_cast<NETINFO_ITEM*>( far.m_net )->GetNetname();

        add( wxString::Format( _( "%s ends at %s, %s from the spine: not reached" ), name,
                               where( far.m_pad ), LengthText( far.m_off, 1 ) ) );
    }

    return text;
}


void BRAID_PLACER::EndPeelDrag( bool aKeep )
{
    if( !IsPeelDragging() )
        return;

    if( !aKeep )
    {
        m_peelNudges = m_peelDragNudgesBefore;
        m_peelToEnd = m_peelDragToEndBefore;

        auto it = m_peelDragShown.end();

        for( auto i = m_peelDragShown.begin(); i != m_peelDragShown.end(); ++i )
        {
            if( i->second.m_bundle == m_peelDragBase )
                it = i;
        }

        if( it != m_peelDragShown.end() )
            putShown( it->second );
        else
            rebuildBranch();
    }

    BRAID_TRACE( wxT( "peel drag %s: %s" ), NetName( m_peelDragHandle.m_index ),
                 aKeep ? wxT( "kept" ) : wxT( "put back" ) );

    m_peelDragNet = nullptr;
    m_peelDragBase.reset();
    m_peelDragShown.clear();
}

}
