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

#include <vector>

#include <math/vector2d.h>

#include "pns_line.h"
#include "pns_node.h"
#include "pns_placement_algo.h"

namespace PNS {

class ROUTER;

/**
 * Braid router placement algorithm (milestone 1 spike).
 *
 * The spike proves the placement, branch and commit plumbing: clicks lay down the vertices
 * of a spine polyline, the head follows the cursor, and finishing commits the spine as one
 * straight-segment track on the start item's net, in one undo step.  No walkaround, no
 * shove, no bundle yet; DRC is the board's business.  See braid-router's
 * docs/kicad-native-plan.md, milestone 1.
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
    const std::vector<NET_HANDLE> CurrentNets() const override { return { m_net }; }
    int CurrentLayer() const override { return m_layer; }
    NODE* CurrentNode( bool aLoopsRemoved = false ) const override;

    void GetModifiedNets( std::vector<NET_HANDLE>& aNets ) const override;

    /// The fixed spine vertices, start first (the head is not included).
    const std::vector<VECTOR2I>& Spine() const { return m_spine; }

private:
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
    bool                  m_idle;
};

}

#endif // __PNS_BRAID_PLACER_H
