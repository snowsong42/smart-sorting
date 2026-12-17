#pragma once
#include "config.h"

bool raiseServo();
void stopZMotion();
bool lowerForInspectionDrop();
bool zDescendToContact(int16_t preOpenUs=C::zPreOpenUs,bool (*preOpen)()=nullptr,
                       int16_t maxUs=C::zProbeMaxUs);
