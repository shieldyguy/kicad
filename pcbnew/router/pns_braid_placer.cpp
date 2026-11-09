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

#include <geometry/shape_line_chain.h>

#include "pns_router.h"
#include "pns_sizes_settings.h"

namespace PNS {

BRAID_PLACER::BRAID_PLACER( ROUTER* aRouter ) :
        PLACEMENT_ALGO( aRouter ),
        m_world( nullptr ),
        m_branch( nullptr ),
        m_net( nullptr ),
        m_layer( 0 ),
        m_width( 0 ),
        m_idle( true )
{
}


BRAID_PLACER::~BRAID_PLACER() = default;


void BRAID_PLACER::UpdateSizes( const SIZES_SETTINGS& aSizes )
{
    m_width = aSizes.TrackWidth();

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

    rebuildBranch();
    return true;
}


bool BRAID_PLACER::Move( const VECTOR2I& aP, ITEM* aEndItem )
{
    if( m_idle )
        return false;

    m_head = aP;
    rebuildBranch();
    return true;
}


bool BRAID_PLACER::FixRoute( const VECTOR2I& aP, ITEM* aEndItem, bool aForceFinish )
{
    if( m_idle )
        return false;

    m_head = aP;

    // Snapping onto an item of our own net ends the spine there, like a single track does
    const bool onTarget = aEndItem && m_net && aEndItem->Net() == m_net;

    if( !aForceFinish && !onTarget )
    {
        // Lay down another spine vertex and keep going
        if( m_spine.back() != aP )
            m_spine.push_back( aP );

        rebuildBranch();
        return false;
    }

    // A double-click or End finishes on the last fixed vertex; a target takes the head too
    commitSpine( onTarget );
    return true;
}


std::optional<VECTOR2I> BRAID_PLACER::UnfixRoute()
{
    if( m_idle || m_spine.size() < 2 )
        return std::nullopt;

    m_spine.pop_back();
    rebuildBranch();
    return m_spine.back();
}


bool BRAID_PLACER::CommitPlacement()
{
    if( m_idle )
        return false;

    return commitSpine( false );
}


bool BRAID_PLACER::AbortPlacement()
{
    if( m_world )
        m_world->KillChildren();

    m_branch = nullptr;
    m_idle = true;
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

    m_currentTrace = buildLine( true );
    return ITEM_SET( &m_currentTrace );
}


NODE* BRAID_PLACER::CurrentNode( bool aLoopsRemoved ) const
{
    return m_branch ? m_branch : m_world;
}


void BRAID_PLACER::GetModifiedNets( std::vector<NET_HANDLE>& aNets ) const
{
    if( m_net )
        aNets.push_back( m_net );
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
    // The preview is the head line drawn by the router; the branch stays empty until a commit,
    // so every frame starts from the live world
    m_world->KillChildren();
    m_branch = m_world->Branch();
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

}
