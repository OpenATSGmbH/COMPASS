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

#include "msghandler.h"
#include "stacktrace_format.h"
#include "logmodel.h"

#include <QCoreApplication>
#include <QMetaObject>
#include "json.hpp"

namespace msghandler
{

boost::mutex                         MessageHandler::critical_error_mutex_;
Message                              MessageHandler::critical_error_msg_;
bool                                 MessageHandler::critical_error_msg_set_{false};
MessageHandler::CriticalErrorHandler MessageHandler::critical_error_handler_;
LogStore*                            MessageHandler::log_store_{nullptr};

std::string currentStackTrace()
{
    return stacktrace_format::current();
}

/**
 */
void MessageHandler::init(LogStore& log_store)
{
    log_store_ = &log_store;
}

/**
 */
std::string MessageHandler::severityToString(Severity severity)
{
    switch(severity)
    {
        case Severity::Info:
            return "info";
        case Severity::Warning:
            return "warning";
        case Severity::Error:
            return "error";
        case Severity::Critical:
            return "critical";
        case Severity::Abort:
            return "abort";
    }
    return "";
}

/**
 */
LogStream MessageHandler::getStream(log4cpp::CategoryStream& strm,
                                    Severity severity,
                                    const std::string& component,
                                    int err_code,
                                    const std::string& file,
                                    int line,
                                    const nlohmann::json& info,
                                    const std::string& stack_trace,
                                    bool user_level)
{
    auto cb = [ &strm, severity, component, err_code, file, line, info, stack_trace, user_level ] (const std::string& content)
    {
        Message msg;
        msg.content     = content.empty() ? component : content;  // Use component as message if content is empty
        msg.severity    = severity;
        msg.component   = component;
        msg.err_code    = err_code;
        msg.file        = file;
        msg.line        = line;
        msg.info        = info;
        msg.stack_trace = stack_trace;
        msg.user_level  = user_level;

        //log message on stream end
        MessageHandler::commit(strm, msg);
    };

    return LogStream(cb);
}

/**
 */
void MessageHandler::commit(log4cpp::CategoryStream& strm,
                         const Message& msg)
{
#if 0
    strm << "[Logged Message] (user level = " << msg.user_level << ")\n"
         << "severity:     " << MessageHandler::severityToString(msg.severity) << "\n"
         << "component:    " << msg.component << "\n"
         << "errcode:      " << msg.err_code << "\n"
         << "file:         " << msg.file << (msg.line >= 0 ? " (Line " + std::to_string(msg.line) + ")" : "") << "\n"
         << "info:         " << (msg.info.is_null() ? "-" : msg.info.dump()) << "\n"
         << "stacktrace:   " << (msg.stack_trace.empty() ? "-" : "\n" + msg.stack_trace) << "\n"
         << "show to user: " << (msg.user_level ? "true" : "false") << "\n"
         << "abort app:    " << (msg.severity == Severity::Abort ? "true" : "false") << "\n"
         << msg.content
         << "\n";
#endif

    if (msg.user_level)
        MessageHandler::handleUserLevelMessage(strm, msg);
    else
        MessageHandler::handleSystemLevelMessage(strm, msg);
}

/**
 */
void MessageHandler::log(log4cpp::CategoryStream& strm,
                         const Message& msg)
{
    logMessageFancy(strm, msg);
}

/**
 */
void MessageHandler::logMessageFancy(log4cpp::CategoryStream& strm,
                                     const Message& msg)
{
    if (msg.severity == Severity::Info)
    {
        strm << msg.content;
    }
    else if (msg.severity == Severity::Warning ||
             msg.severity == Severity::Error)
    {
        strm << msg.file << " Line" << msg.line << ": " << msg.content;
    }
    else if (msg.severity == Severity::Critical ||
             msg.severity == Severity::Abort)
    {
        bool aborting = msg.severity == Severity::Abort;
        bool show_st  = aborting && !msg.stack_trace.empty();

        strm << "Encountered critical error" << (aborting ? ", going into shutdown" : "") << "\n"
             << "\n"
             << "Error:       " << (msg.content.empty() ? "Unknown error" : msg.content) << "\n"
             << "Error Code:  " << msg.err_code << "\n"
             << "Component:   " << (msg.component.empty() ? "Unknown" : msg.component) << "\n"
             << "File:        " << msg.file << "\n"
             << "Line:        " << msg.line << "\n"
             << (show_st ? "\n" : "")
             << (show_st ? msg.stack_trace : "")
             << (show_st ? "\n" : "")
             << (aborting ? "Aborting..." : "");
    }
}

/**
 */
void MessageHandler::addToTaskLog(const Message& msg)
{
    if (!log_store_)
        return;

    //execute in thread space of QApplication (main thread)
    if (msg.severity == Severity::Info)
    {
        QMetaObject::invokeMethod(qApp,
                                  [ msg ] () { if (log_store_) log_store_->logInfo(msg.component, {}, msg.info) << msg.content; },
                                  Qt::AutoConnection);
    }
    else if (msg.severity == Severity::Warning)
    {
        QMetaObject::invokeMethod(qApp,
                                  [ msg ] () { if (log_store_) log_store_->logWarn(msg.component, {}, msg.info) << msg.content; },
                                  Qt::AutoConnection);
    }
    else if (msg.severity == Severity::Error)
    {
        QMetaObject::invokeMethod(qApp,
                                  [ msg ] () { if (log_store_) log_store_->logError(msg.component, msg.err_code, msg.info) << msg.content; },
                                  Qt::AutoConnection);
    }
}

/**
 */
bool MessageHandler::compileBugReport(const Message& msg)
{
    loginf << "Compiling bug report";

    //@TODO
    return true;
}

/**
 */
void MessageHandler::handleSystemLevelMessage(log4cpp::CategoryStream& strm,
                                              const Message& msg)
{
    //log message first
    MessageHandler::log(strm, msg);

    //report critical error
    if (msg.severity == Severity::Critical)
        MessageHandler::reportCriticalError(msg);
}

/**
 */
void MessageHandler::handleUserLevelMessage(log4cpp::CategoryStream& strm,
                                            const Message& msg)
{
    //log message first
    MessageHandler::log(strm, msg);

    //add to task log
    MessageHandler::addToTaskLog(msg);

    //report critical error
    if (msg.severity == Severity::Critical)
        MessageHandler::reportCriticalError(msg);
}

/**
 * Installs the handler showing a critical error to the user (UI host), nullptr uninstalls it.
 * - thread-safe
 */
void MessageHandler::setCriticalErrorHandler(const CriticalErrorHandler& handler)
{
    boost::mutex::scoped_lock lock(critical_error_mutex_);

    critical_error_handler_ = handler;
}

/**
 * Reports a critical error to the message handler.
 * - thread-safe
 * - critical error can only be set once until it is handled
 * - with an installed handler the error is handled on the main thread, else it is only logged
 */
void MessageHandler::reportCriticalError(const Message& msg)
{
    boost::mutex::scoped_lock lock(critical_error_mutex_);

    //already set?
    if (critical_error_msg_set_)
        return;

    critical_error_msg_set_ = true;
    critical_error_msg_     = msg;

    //queued => never blocks the reporting thread, the handler runs in the main thread's event loop
    if (critical_error_handler_ && QCoreApplication::instance())
        QMetaObject::invokeMethod(QCoreApplication::instance(),
                                  [] () { MessageHandler::handleCriticalError(); },
                                  Qt::QueuedConnection);
}

/**
 */
bool MessageHandler::hasCriticalError()
{
    return critical_error_msg_set_;
}

/**
 */
Message MessageHandler::criticalError()
{
    return critical_error_msg_;
}

/**
 * Handles any set critical error: passes it to the installed handler (it was logged when reported).
 * - thread-safe, the handler is called on the calling thread (main thread when queued by reportCriticalError())
 * Notice: the handler is called without the lock held => other threads may report meanwhile (e.g. while a box is shown).
 */
bool MessageHandler::handleCriticalError()
{
    Message              msg;
    CriticalErrorHandler handler;

    {
        boost::mutex::scoped_lock lock(critical_error_mutex_);

        //already fetched?
        if (!critical_error_msg_set_)
            return false;

        msg     = critical_error_msg_;
        handler = critical_error_handler_;

        //handled => reset flag
        critical_error_msg_set_ = false;
    }

    if (handler)
        handler(msg);

    return true;
}

}
