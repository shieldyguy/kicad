/*
 * KiRouter - a push-and-(sometimes-)shove PCB router
 *
 * Copyright (C) 2013-2020 CERN
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 * Author: Tomasz Wlostowski <tomasz.wlostowski@cern.ch>
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include <memory>
#include <set>

#include "pns_arc.h"
#include "pns_line.h"
#include "pns_solid.h"
#include "pns_router.h"
#include "pns_shove.h"
#include "pns_via.h"
#include "pns_walkaround.h"

#include "pns_component_dragger.h"
#include "pns_debug_decorator.h"

namespace PNS
{

COMPONENT_DRAGGER::COMPONENT_DRAGGER( ROUTER* aRouter ) : DRAG_ALGO( aRouter )
{
    // ensure all variables are initialized
    m_dragStatus = false;
    m_currentNode = nullptr;
}


COMPONENT_DRAGGER::~COMPONENT_DRAGGER()
{
}


bool COMPONENT_DRAGGER::Start( const VECTOR2I& aP, ITEM_SET& aPrimitives )
{
    assert( m_world );

    m_currentNode         = nullptr;
    m_initialDraggedItems = aPrimitives;
    m_p0                  = aP;

    std::unordered_set<LINKED_ITEM*> seenItems;

    auto addLinked =
            [&]( SOLID* aSolid, const JOINT* aJoint, LINKED_ITEM* aItem, VECTOR2I aOffset = {} )
            {
                if( seenItems.count( aItem ) )
                    return;

                seenItems.insert( aItem );

                // Segments that go directly between two linked pads are special-cased
                VECTOR2I otherEnd = ( aJoint->Pos() == aItem->Anchor( 0 ) ) ? aItem->Anchor( 1 )
                                                                            : aItem->Anchor( 0 );
                const JOINT* otherJoint = m_world->FindJoint( otherEnd, aItem->Layer(), aItem->Net() );

                if( otherJoint && otherJoint->LinkCount( ITEM::SOLID_T ) )
                {
                    for( ITEM* otherItem : otherJoint->LinkList() )
                    {
                        if( aPrimitives.Contains( otherItem ) )
                        {
                            m_fixedItems.insert( aItem );
                            return;
                        }
                    }
                }

                int segIndex;
                DRAGGED_CONNECTION cn;

                cn.origLine    = m_world->AssembleLine( aItem, &segIndex );
                cn.attachedPad = aSolid;
                cn.offset      = aOffset;

                // Lines that go directly between two linked pads are also special-cased
                const SHAPE_LINE_CHAIN& line = cn.origLine.CLine();
                const JOINT* jA = m_world->FindJoint( line.CPoint( 0 ), aItem->Layer(), aItem->Net() );
                const JOINT* jB = m_world->FindJoint( line.CLastPoint(), aItem->Layer(), aItem->Net() );

                wxASSERT( jA == aJoint || jB == aJoint );
                const JOINT* jSearch = ( jA == aJoint ) ? jB : jA;

                if( jSearch && jSearch->LinkCount( ITEM::SOLID_T ) )
                {
                    for( ITEM* otherItem : jSearch->LinkList() )
                    {
                        if( aPrimitives.Contains( otherItem ) )
                        {
                            for( ITEM* item : cn.origLine.Links() )
                                m_fixedItems.insert( item );

                            return;
                        }
                    }
                }

                m_conns.push_back( std::move( cn ) );
            };

    for( ITEM* item : aPrimitives.Items() )
    {
        if( item->Kind() != ITEM::SOLID_T )
            continue;

        SOLID* solid = static_cast<SOLID*>( item );

        m_solids.insert( solid );

        if( !item->IsRoutable() )
            continue;

        const JOINT* jt = m_world->FindJoint( solid->Pos(), solid );

        for( ITEM* link : jt->LinkList() )
        {
            if( link->OfKind( ITEM::SEGMENT_T | ITEM::ARC_T ) )
                addLinked( solid, jt, static_cast<LINKED_ITEM*>( link ) );
        }

        std::vector<JOINT*> extraJoints;

        m_world->QueryJoints( solid->Hull().BBox(), extraJoints, solid->Layers(),
                              ITEM::SEGMENT_T | ITEM::ARC_T );

        for( JOINT* extraJoint : extraJoints )
        {
            if( extraJoint->Net() == jt->Net() && extraJoint->LinkCount() == 1 )
            {
                LINKED_ITEM* li = static_cast<LINKED_ITEM*>( extraJoint->LinkList().front() );

                // A track ending inside the pad but off its centre.  ITEM::Collide never
                // reports a same-net pair, so the end is tested against the pad's shape.
                const SHAPE* padShape = solid->Shape( li->Layer() );

                if( padShape && padShape->Collide( extraJoint->Pos(), 0 ) )
                    addLinked( solid, extraJoint, li, extraJoint->Pos() - solid->Pos() );
            }
        }
    }

    return true;
}


bool COMPONENT_DRAGGER::Drag( const VECTOR2I& aP )
{
    assert( m_world );

    m_world->KillChildren();
    m_currentNode = m_world->Branch();

    for( ITEM* item : m_initialDraggedItems )
        m_currentNode->Remove( item );

    m_draggedItems.Clear();

    std::vector<ITEM*> moved;   // the pads and pad-to-pad segments where they now are
    std::vector<LINE>  heads;   // the lines that follow the pads, linked into m_currentNode

    for( SOLID* s : m_solids )
    {
        VECTOR2I               p_next = aP - m_p0 + s->Pos();
        std::unique_ptr<SOLID> snew( static_cast<SOLID*>( s->Clone() ) );
        snew->SetPos( p_next );

        m_draggedItems.Add( snew.get() );
        moved.push_back( snew.get() );
        m_currentNode->Add( std::move( snew ) );

        if( !s->IsRoutable() )
            continue;

        for( DRAGGED_CONNECTION& l : m_conns )
        {
            if( l.attachedPad == s )
            {
                l.p_orig = s->Pos() + l.offset;
                l.p_next = p_next + l.offset;
            }
        }
    }

    for( ITEM* item : m_fixedItems )
    {
        m_currentNode->Remove( item );

        switch( item->Kind() )
        {
        case ITEM::SEGMENT_T:
        {
            SEGMENT*                 s = static_cast<SEGMENT*>( item );
            std::unique_ptr<SEGMENT> s_new( s->Clone() );

            SEG orig = s->Seg();
            s_new->SetEnds( aP - m_p0 + orig.A, aP - m_p0 + orig.B );

            m_draggedItems.Add( s_new.get() );
            moved.push_back( s_new.get() );
            m_currentNode->Add( std::move( s_new ) );

            break;
        }

        case ITEM::ARC_T:
        {
            ARC* a = static_cast<ARC*>( item );
            std::unique_ptr<ARC> a_new( a->Clone() );

            SHAPE_ARC& arc = a_new->Arc();
            arc.Move( aP - m_p0 );

            m_draggedItems.Add( a_new.get() );
            moved.push_back( a_new.get() );
            m_currentNode->Add( std::move( a_new ) );
            break;
        }

        default:
            wxFAIL_MSG( wxT( "Unexpected item type in COMPONENT_DRAGGER::m_fixedItems" ) );
        }
    }

    for( COMPONENT_DRAGGER::DRAGGED_CONNECTION& cn : m_conns )
    {
        LINE l_new( cn.origLine );
        l_new.Unmark();
        l_new.ClearLinks();
        l_new.DragCorner( cn.p_next, cn.origLine.CLine().Find( cn.p_orig ) );

        PNS_DBG( Dbg(), AddItem, &l_new, BLUE, 0, wxT( "cdrag-new-fanout" ) );

        // With shove the followed lines go in as they come out of the shove
        if( !m_shoveObstacles )
            m_draggedItems.Add( l_new );

        LINE l_orig( cn.origLine );
        m_currentNode->Remove( l_orig );
        m_currentNode->Add( l_new );

        if( m_shoveObstacles )
            heads.push_back( l_new );
    }

    m_walked = 0;
    m_cut = 0;
    m_shoveFailure.clear();
    m_dragStatus = true;
    m_offset = aP - m_p0;

    if( m_shoveObstacles )
        m_dragStatus = shoveAside( heads, moved );

    return true;
}


bool COMPONENT_DRAGGER::shoveAside( std::vector<LINE>& aHeads, const std::vector<ITEM*>& aMoved )
{
    ROUTER_IFACE* iface = Router()->GetInterface();
    NODE*         base = m_currentNode;

    auto netOf =
            [&]( const ITEM* aItem ) -> wxString
            {
                wxString name = iface->GetNetName( aItem->Net() );
                return name.IsEmpty() ? wxString( wxT( "no net" ) ) : name;
            };

    // A moved pad as a shove head: a thin track around the inside of its bounding box, its
    // outer edge on the pad's, so the shove pushes what the pad lands on as it pushes from a
    // track and the part's own lines, crossing it on the same net, are not in its way.  The
    // ring is never committed.  One per layer.
    auto padHeads =
            [&]( ITEM* aItem, std::vector<LINE>& aOut ) -> bool
            {
                if( aItem->Kind() == ITEM::SEGMENT_T )
                {
                    SEGMENT* seg = static_cast<SEGMENT*>( aItem );
                    LINE     stub;

                    stub.SetShape( SHAPE_LINE_CHAIN( { seg->Seg().A, seg->Seg().B } ) );
                    stub.SetWidth( seg->Width() );
                    stub.SetLayer( seg->Layer() );
                    stub.SetNet( seg->Net() );
                    aOut.push_back( stub );
                    return true;
                }

                if( aItem->Kind() != ITEM::SOLID_T )
                    return false;

                SOLID*         solid = static_cast<SOLID*>( aItem );
                const PNS_LAYER_RANGE& layers = solid->Layers();

                for( int layer = layers.Start(); layer <= layers.End(); ++layer )
                {
                    const SHAPE* shape = solid->Shape( layer );

                    if( !shape )
                        continue;

                    BOX2I box = shape->BBox();
                    int   t = std::max( 2000, std::min( 50000, (int) std::min( box.GetWidth(), box.GetHeight() ) / 4 ) );

                    box.Inflate( -t / 2 );

                    SHAPE_LINE_CHAIN chain( { box.GetOrigin(), VECTOR2I( box.GetRight(), box.GetTop() ),
                                              box.GetEnd(), VECTOR2I( box.GetLeft(), box.GetBottom() ),
                                              VECTOR2I( box.GetLeft(), box.GetTop() + t ) } );
                    LINE             stub;

                    stub.SetShape( chain );
                    stub.SetWidth( t );
                    stub.SetLayer( layer );
                    stub.SetNet( solid->Net() );
                    aOut.push_back( stub );
                }

                return true;
            };

    // One try on a branch of the dragged state.  The lines that follow the pads, and the moved
    // pads as stubs, shove what they hit.  With aWalk, a followed line that now crosses a
    // sibling pad is first walked around the pads (around everything when aWalkAll).  With
    // aCut the part's own lines are taken up instead (the followed lines, and the lines into a
    // junction a pad lands on) and only the pads shove: the caller lays those nets again.
    // Returns the cleared node, or nullptr and why not.
    auto attempt =
            [&]( bool aWalk, bool aWalkAll, bool aCut, wxString& aWhy, int& aWalked, int& aCutCount,
                 ITEM_SET& aFinal ) -> NODE*
            {
                NODE*                 work = base->Branch();
                std::vector<LINE>     heads = aHeads;
                std::vector<LINE>     stubs;
                std::set<int>         walkedHeads;

                aWalked = 0;
                aCutCount = 0;

                // A followed line whose far end, a bare junction of its net, now sits under one
                // of the part's other pads: the junction goes with the part, and every line
                // into it bends there, as the followed lines bend at the pads
                for( size_t i = 0; i < heads.size(); ++i )
                {
                    for( bool atStart : { true, false } )
                    {
                        const VECTOR2I p = atStart ? heads[i].CPoint( 0 ) : heads[i].CLastPoint();
                        bool           under = false;

                        for( ITEM* m : aMoved )
                        {
                            if( m->Kind() != ITEM::SOLID_T || m->Net() == heads[i].Net() )
                                continue;

                            const SHAPE* shape = m->Shape( heads[i].Layer() );
                            int          clearance = work->GetClearance( m, &heads[i], true );

                            if( shape && shape->Collide( p, clearance + heads[i].Width() / 2 ) )
                                under = true;
                        }

                        const JOINT* jt = under ? work->FindJoint( p, heads[i].Layer(), heads[i].Net() ) : nullptr;

                        if( !jt )
                            continue;

                        std::vector<ITEM*> links( jt->LinkList().begin(), jt->LinkList().end() );
                        bool               bare = true;

                        for( ITEM* link : links )
                            bare &= link->OfKind( ITEM::SEGMENT_T | ITEM::ARC_T );

                        if( !bare )
                            continue;   // a via or a pad there does not move with the part

                        const VECTOR2I q = p + m_offset;

                        for( ITEM* link : links )
                        {
                            if( heads[i].ContainsLink( static_cast<LINKED_ITEM*>( link ) ) )
                                continue;

                            LINE other = work->AssembleLine( static_cast<LINKED_ITEM*>( link ) );

                            if( aCut )
                            {
                                work->Remove( other );
                                aCutCount++;
                                continue;
                            }

                            LINE bent( other );
                            bent.ClearLinks();
                            bent.DragCorner( q, other.CLine().Find( p ) );
                            work->Remove( other );
                            work->Add( bent );
                            heads.push_back( bent );
                        }

                        if( aCut )
                            break;

                        LINE bent( heads[i] );
                        bent.ClearLinks();
                        bent.DragCorner( q, heads[i].CLine().Find( p ) );
                        work->Remove( heads[i] );
                        work->Add( bent );
                        heads[i] = bent;
                    }
                }

                if( aCut )
                {
                    for( LINE& head : heads )
                    {
                        work->Remove( head );
                        aCutCount++;
                    }

                    heads.clear();
                }

                for( ITEM* m : aMoved )
                {
                    padHeads( m, stubs );

                    if( !aWalk )
                        continue;

                    NODE::OBSTACLES obstacles;
                    work->QueryColliding( m, obstacles );

                    for( const OBSTACLE& obs : obstacles )
                    {
                        if( !obs.m_item->OfKind( ITEM::SEGMENT_T | ITEM::ARC_T ) )
                            continue;

                        LINKED_ITEM* li = static_cast<LINKED_ITEM*>( obs.m_item );
                        int          headIdx = -1;

                        for( size_t i = 0; i < heads.size(); ++i )
                        {
                            if( heads[i].ContainsLink( li ) )
                                headIdx = (int) i;
                        }

                        // Another net's line is the stubs' to shove
                        if( headIdx < 0 || walkedHeads.count( headIdx ) )
                            continue;

                        walkedHeads.insert( headIdx );
                        work->Remove( heads[headIdx] );

                        WALKAROUND walk( work, Router() );
                        walk.SetDebugDecorator( Dbg() );
                        walk.SetLogger( Logger() );
                        walk.SetSolidsOnly( !aWalkAll );
                        walk.SetIterationLimit( Settings().WalkaroundIterationLimit() );
                        walk.SetLengthLimit( true, 3.0 );
                        walk.SetAllowedPolicies( { WALKAROUND::WP_CW, WALKAROUND::WP_CCW,
                                                   WALKAROUND::WP_SHORTEST } );

                        LINE init( heads[headIdx] );
                        init.ClearLinks();

                        WALKAROUND::RESULT wr = walk.Route( init );
                        int                best = -1;

                        // The shortest way round that got there
                        for( int pol : { WALKAROUND::WP_SHORTEST, WALKAROUND::WP_CW, WALKAROUND::WP_CCW } )
                        {
                            if( wr.status[pol] == WALKAROUND::ST_DONE
                                && ( best < 0 || wr.lines[pol].CLine().Length() < wr.lines[best].CLine().Length() ) )
                            {
                                best = pol;
                            }
                        }

                        if( best < 0 )
                        {
                            aWhy = wxString::Format( wxT( "the %s track that follows the part could not be walked "
                                                          "around its other pads" ),
                                                     netOf( li ) );
                            return nullptr;
                        }

                        LINE walked( wr.lines[best] );
                        walked.ClearLinks();
                        work->Add( walked );
                        heads[headIdx] = walked;
                        aWalked++;
                    }
                }

                NODE* pre = work->Branch();

                for( LINE& head : heads )
                    pre->Remove( head );

                if( !heads.empty() || !stubs.empty() )
                {
                    SHOVE shove( pre, Router() );
                    shove.SetDebugDecorator( Dbg() );
                    shove.SetLogger( Logger() );
                    shove.SetDefaultShovePolicy( SHOVE::SHP_SHOVE );

                    // The pads first: a track the pads push clear no longer stands between a
                    // followed line and the pad it would be pushed into
                    for( const LINE& stub : stubs )
                        shove.AddHeads( stub, SHOVE::SHP_SHOVE | SHOVE::SHP_DONT_OPTIMIZE );

                    for( const LINE& head : heads )
                    {
                        LINE h( head );
                        h.ClearLinks();
                        shove.AddHeads( h, SHOVE::SHP_SHOVE | SHOVE::SHP_DONT_OPTIMIZE );
                    }

                    SHOVE::SHOVE_STATUS st = shove.Run();

                    if( st != SHOVE::SH_OK )
                    {
                        static const char* names[] = { "ok", "nothing to shove", "incomplete", "head modified",
                                                       "try walk" };
                        aWhy = wxString::Format( wxT( "the shove could not clear the way (%s, %d heads, %d pad stubs)" ),
                                                 names[std::clamp( (int) st, 0, 4 )], (int) heads.size(),
                                                 (int) stubs.size() );
                        return nullptr;
                    }

                    pre = shove.CurrentNode();

                    for( int i = 0; i < (int) heads.size(); ++i )
                    {
                        if( shove.HeadsModified( (int) stubs.size() + i ) )
                            heads[i] = shove.GetModifiedHead( (int) stubs.size() + i );
                    }
                }

                NODE* out = pre->Branch();
                aFinal.Clear();

                for( LINE& head : heads )
                {
                    LINE f( head );
                    f.ClearLinks();
                    aFinal.Add( f );
                    out->Add( f );
                }

                for( ITEM* m : aMoved )
                {
                    if( NODE::OPT_OBSTACLE obs = out->CheckColliding( m ) )
                    {
                        aWhy = wxString::Format( wxT( "a moved pad of %s still meets %s" ), netOf( m ),
                                                 netOf( obs->m_item ) );
                        return nullptr;
                    }
                }

                for( ITEM* f : aFinal.Items() )
                {
                    if( NODE::OPT_OBSTACLE obs = out->CheckColliding( f ) )
                    {
                        aWhy = wxString::Format( wxT( "%s still meets %s after the shove" ), netOf( f ),
                                                 netOf( obs->m_item ) );
                        return nullptr;
                    }
                }

                return out;
            };

    // The followed lines as the drag bent them first; then walked round the part's other pads,
    // then round everything; each time shoving from there.  Last, when the caller allows it,
    // the part's own lines taken up and only the pads shoving.
    struct TRY
    {
        bool        walk;
        bool        walkAll;
        bool        cut;
        const char* name;
    };

    wxString why;
    int      walked = 0;
    int      cut = 0;
    ITEM_SET finals;
    NODE*    cleared = nullptr;

    for( const TRY& t : { TRY{ false, false, false, "as dragged" }, TRY{ true, false, false, "walked round the pads" },
                          TRY{ true, true, false, "walked round everything" },
                          TRY{ false, false, true, "its own lines taken up" } } )
    {
        if( t.cut && !m_cutAllowed )
            continue;

        wxString whyNot;
        cleared = attempt( t.walk, t.walkAll, t.cut, whyNot, walked, cut, finals );

        if( cleared )
            break;

        why += ( why.IsEmpty() ? wxString() : wxString( wxT( "; " ) ) ) + wxString::FromUTF8( t.name )
               + wxT( ": " ) + whyNot;
    }

    if( !cleared )
    {
        m_shoveFailure = why;
        return false;
    }

    m_currentNode = cleared;
    m_walked = walked;
    m_cut = cut;

    for( ITEM* f : finals.Items() )
        m_draggedItems.Add( *static_cast<LINE*>( f ) );

    return true;
}


bool COMPONENT_DRAGGER::FixRoute( bool aForceCommit )
{
    NODE* node = CurrentNode();

    if( node && m_shoveObstacles )
    {
        if( !m_dragStatus && !aForceCommit )
            return false;

        Router()->CommitRouting( node );
        return true;
    }

    if( node )
    {
        if( Settings().AllowDRCViolations() || aForceCommit || !node->CheckColliding( m_draggedItems ) )
        {
            Router()->CommitRouting( node );
            return true;
        }
    }

    return false;
}


NODE* COMPONENT_DRAGGER::CurrentNode() const
{
    return m_currentNode ? m_currentNode : m_world;
}


const ITEM_SET COMPONENT_DRAGGER::Traces()
{
    return m_draggedItems;
}

}; // namespace PNS
