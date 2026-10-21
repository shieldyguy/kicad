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

#ifndef __PNS_COMPONENT_DRAGGER_H
#define __PNS_COMPONENT_DRAGGER_H

#include <vector>
#include <wx/string.h>
#include <math/vector2d.h>

#include "pns_drag_algo.h"

namespace PNS
{
class ROUTER;
class OPTIMIZER;

/**
 * COMPONENT_DRAGGER
 *
 * Implements component dragging algorithm.
 */
class COMPONENT_DRAGGER : public DRAG_ALGO
{
public:
    COMPONENT_DRAGGER( ROUTER* aRouter );
    ~COMPONENT_DRAGGER();


    /**
     * Function Start()
     *
     * Starts routing a single track at point aP, taking item aStartItem as anchor
     * (unless NULL). Returns true if a dragging operation has started.
     */
    bool Start( const VECTOR2I& aP, ITEM_SET& aPrimitives ) override;

    /**
     * Function Drag()
     *
     * Drags the current segment/corner/via to the point aP.
     * @return true, if dragging finished with success.
     */
    bool Drag( const VECTOR2I& aP ) override;

    /**
     * Function FixRoute()
     *
     * Checks if the result of current dragging operation is correct
     * and eventually commits it to the world.
     * @return true, if dragging finished with success.
     */
    bool FixRoute( bool aForceCommit ) override;

    /**
     * Function CurrentNode()
     *
     * Returns the most recent world state, including all
     * items changed due to dragging operation.
     */
    NODE* CurrentNode() const override;

    /**
     * Function CurrentNets()
     *
     * Returns the net(s) of currently dragged item(s).
     * Currently unused for component dragging.
     */
    const std::vector<NET_HANDLE> CurrentNets() const override
    {
        return std::vector<NET_HANDLE>();
    }

    /**
     * Function CurrentLayer()
     *
     * Returns the layer of currently dragged item(s).
     * Currently unused for component dragging.
     */
    virtual int CurrentLayer() const override
    {
        return UNDEFINED_LAYER;
    }

    /**
     * Function Traces()
     *
     * Returns the set of dragged items.
     */
    const ITEM_SET Traces() override;

    virtual PNS::DRAG_MODE Mode() const override
    {
        return PNS::DM_COMPONENT;
    }

    bool GetForceMarkObstaclesMode( bool* aDragStatus ) const override
    {
        *aDragStatus = m_dragStatus;
        return false;
    }

    /**
     * Clear the way for the dragged footprint: another net's line that a moved pad lands on
     * is walked around the pads, and the lines that follow the pads, with the walked ones,
     * shove what they hit.  Off by default (the interactive drag only marks a collision);
     * the API's DragFootprint turns it on.
     */
    void SetShoveObstacles( bool aEnable ) { m_shoveObstacles = aEnable; }

    /// Why the last Drag() could not clear the way, empty when it did
    const wxString& ShoveFailure() const { return m_shoveFailure; }

    /// The part's own lines the last Drag() walked around its other pads
    int WalkedCount() const { return m_walked; }

    /**
     * Allow a last try that takes up the part's own lines (the followed lines, and the lines
     * into a junction one of its pads lands on) and lets only the pads shove; the caller lays
     * those nets again.  Off by default.
     */
    void SetCutAllowed( bool aAllow ) { m_cutAllowed = aAllow; }

    /// Lines the last Drag() took up, 0 unless it came to that
    int CutCount() const { return m_cut; }

private:
    bool shoveAside( std::vector<LINE>& aHeads, const std::vector<ITEM*>& aMoved );

    struct DRAGGED_CONNECTION
    {
        LINE     origLine;
        SOLID*   attachedPad;
        VECTOR2I p_orig, p_next;
        VECTOR2I offset;
    };

    std::set<SOLID*>                m_solids;       // Pads being dragged
    std::set<ITEM*>                 m_fixedItems;   // Items being moved along with pads
    std::vector<DRAGGED_CONNECTION> m_conns;        // Lines being dragged with pads

    bool     m_dragStatus;
    ITEM_SET m_draggedItems;
    ITEM_SET m_initialDraggedItems;
    NODE*    m_currentNode;
    VECTOR2I m_p0;

    bool     m_shoveObstacles = false;
    wxString m_shoveFailure;
    int      m_walked = 0;
    bool     m_cutAllowed = false;
    int      m_cut = 0;
    VECTOR2I m_offset;      // the anchor's travel in the last Drag()
};

}; // namespace PNS

#endif
