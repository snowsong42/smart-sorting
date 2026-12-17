#pragma once
namespace Startup {
using Action=void(*)();
void setCompetitionHandlers(Action stopCompetition,Action autoStart);
void begin();
void service();
void home();
void stop();
bool busy();
bool ready();
bool stopped();
const char* name();
void setResetCause(const char* text);
const char* resetCause();
}
