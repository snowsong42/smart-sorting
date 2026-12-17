#pragma once
#include <Arduino.h>

using CompetitionCommandHandler=bool(*)(const char*);
using CompetitionStatusHandler=void(*)(Print&);
using CompetitionTravelHandler=bool(*)(int32_t&,int32_t&);

void setCompetitionHandlers(CompetitionCommandHandler command,
                            CompetitionStatusHandler status,
                            CompetitionTravelHandler travel);
void usbCommand(const char* line);
uint32_t watchInterval();
void serviceCameraProbe();
void printStatus();
void reportConfig();
bool machineBusy();
