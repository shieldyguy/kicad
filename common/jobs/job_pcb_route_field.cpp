/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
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

#include <jobs/job_pcb_route_field.h>

JOB_PCB_ROUTE_FIELD::JOB_PCB_ROUTE_FIELD() :
        JOB( "route_field", false ),
        m_overwriteInput( false ),
        m_saveField( false ),
        m_strict( false ),
        m_noMoveParts( false ),
        m_planeNeck( 0.0 ),
        m_planeMinWidth( 0.0 ),
        m_planeBackgroundWidth( -1.0 ),
        m_planeBridge( -1.0 ),
        m_planeSliver( -1.0 ),
        m_planeClose( -1.0 ),
        m_planeAntipadGap( -1.0 ),
        m_keepBackClear( false ),
        m_progress( false ),
        m_budget( 0.0 )
{
}
