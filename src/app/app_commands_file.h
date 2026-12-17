/*
 * This file is part of OpenATS COMPASS.
 *
 * COMPASS is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * COMPASS is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.

 * You should have received a copy of the GNU General Public License
 * along with COMPASS. If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include "rtcommand.h"
#include "rtcommand_macros.h"

class CompassRoot;

namespace app_commands
{
// open_db
struct RTCommandOpenDB : public rtcommand::RTCommand
{
    explicit RTCommandOpenDB(CompassRoot& root);

    std::string filename_;
    bool        assure_open_ = false;

    virtual rtcommand::IsValid valid() const override;

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(open_db, "opens an existing database file with the given filename, e.g. '/data/file1.db'")
    DECLARE_RTCOMMAND_OPTIONS
};

// open_recent_db
struct RTCommandOpenRecentDB : public rtcommand::RTCommand
{
    explicit RTCommandOpenRecentDB(CompassRoot& root);

    virtual rtcommand::IsValid valid() const override;

protected:
    virtual bool run_impl() override;

    std::string getPath() const;

    int         index = -1;
    std::string filename;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(open_recent_db, "opens a database file from the recent file history")
    DECLARE_RTCOMMAND_OPTIONS
};

// create_db
struct RTCommandCreateDB : public rtcommand::RTCommand
{
    explicit RTCommandCreateDB(CompassRoot& root);

    std::string filename_;

    virtual rtcommand::IsValid valid() const override;

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(create_db, "creates and opens a new database file with the given filename, e.g. '/data/file1.db'")
    DECLARE_RTCOMMAND_OPTIONS
};

// close_db
struct RTCommandCloseDB : public rtcommand::RTCommand
{
    explicit RTCommandCloseDB(CompassRoot& root);

    bool strict_ = false;
protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(close_db, "closes the opened database")
    DECLARE_RTCOMMAND_OPTIONS
};

// quit
struct RTCommandQuit : public rtcommand::RTCommand
{
    explicit RTCommandQuit(CompassRoot& root);

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(quit, "quits the application")
    DECLARE_RTCOMMAND_NOOPTIONS
};
}
