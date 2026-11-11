/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright (C) 2023 Alex Shvartzkop <dudesuchamazing@gmail.com>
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

#ifndef GENERATOR_TOOL_H
#define GENERATOR_TOOL_H

#include <memory>

#include <tools/generator_tool_pns_proxy.h>
#include <pcb_generator.h>
#include <properties/property_mgr.h>


class DIALOG_GENERATORS;
class FIELD_REPLANNER;
class PCB_EDIT_FRAME;
class PROGRESS_REPORTER;
class WX_PROGRESS_REPORTER;

#define GENERATOR_TOOL_NAME "pcbnew.Generators"

/**
 * Handle actions specific to filling copper zones.
 */
class GENERATOR_TOOL : public GENERATOR_TOOL_PNS_PROXY
{
public:
    GENERATOR_TOOL();
    ~GENERATOR_TOOL();

    /// @copydoc TOOL_INTERACTIVE::Reset()
    void Reset( RESET_REASON aReason ) override;

    /// @copydoc TOOL_INTERACTIVE::Init()
    bool Init() override;

    void DestroyManagerDialog();

    int ShowGeneratorsManager( const TOOL_EVENT& aEvent );

    int RegenerateSelected( const TOOL_EVENT& aEvent );
    int RegenerateAllOfType( const TOOL_EVENT& aEvent );
    int RegenerateOutdated( const TOOL_EVENT& aEvent );
    int RegenerateItem( const TOOL_EVENT& aEvent );
    int GenEditAction( const TOOL_EVENT& aEvent );

    /// Wrap selected microvias and traces into a via stack.
    int MakeViaStackFromSelection( const TOOL_EVENT& aEvent );

    /// Remove tuning patterns that were deselected without producing any meanders.
    int RemoveDeselectedEmptyPatterns( const TOOL_EVENT& aEvent );

    /**
     * After a change to the board: braids whose pads changed (a pin swap from the schematic, a
     * pad deleted, a footprint moved) are built again, in the same undo step as the change, when
     * the new bundle is clean and no worse; else they keep their copper and say why they need
     * attention.
     */
    int CheckBraids( const TOOL_EVENT& aEvent );

private:
    /// A route field's plan again came back from its worker thread: its copper put in, in an
    /// undo step of its own (or it needs attention, and says why).
    void fieldReplanned( const KIID& aField );

    /// Set up handlers for various events.
    void setTransitions() override;

    DIALOG_GENERATORS* m_mgrDialog;

    /// RAII PROPERTY_MANAGER listener subscriptions; auto-unregister on
    /// destruction so this tool composes cleanly with other listeners.
    PROPERTY_LISTENER_SUBSCRIPTION m_boardItemListener;
    PROPERTY_LISTENER_SUBSCRIPTION m_generatorListener;

    /// Tuning patterns selected as of the last selection event.
    std::set<KIID> m_selectedTuningPatterns;

    /// CheckBraids() is running (its own commit changes the model too).
    bool m_checkingBraids = false;

    /// Route fields plan again off the UI thread.
    std::unique_ptr<FIELD_REPLANNER> m_fieldReplanner;
    std::shared_ptr<int>             m_alive = std::make_shared<int>( 0 );
};

#endif
