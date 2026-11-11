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

#ifndef FIELD_SETTINGS_FILE_H
#define FIELD_SETTINGS_FILE_H

#include <settings/nested_settings.h>

#include "field_def.h"


/**
 * Route Field's settings kept for the project (in its .kicad_pro, under board.route_field):
 * the last settings and blend a field was planned with, so a new field on a board of this
 * project starts from them, and they survive closing the board.  A field already on the board
 * keeps its own (they are saved with it).
 */
class FIELD_PROJECT_SETTINGS : public NESTED_SETTINGS
{
public:
    static constexpr const char* PATH = "board.route_field";

    FIELD_PROJECT_SETTINGS( JSON_SETTINGS* aParent, const std::string& aPath = PATH );

    /// Nothing kept yet (a project that never had a field).
    bool Empty() const { return !m_kept; }

    /// What is kept, into aDef's settings and blend.
    void ApplyTo( FIELD_DEF& aDef ) const;

    /// Keep aDef's settings and blend.  True when anything changed.
    bool TakeFrom( const FIELD_DEF& aDef );

private:
    bool           m_kept = false;
    FIELD_SETTINGS m_settings;
    double         m_blend = 0.0;
};

#endif // FIELD_SETTINGS_FILE_H
