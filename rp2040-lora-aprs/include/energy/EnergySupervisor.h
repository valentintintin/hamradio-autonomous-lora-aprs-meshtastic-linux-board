#pragma once

// Supervision énergie, appelée par la tâche sensors juste après les mesures : la décision
// sur les relais porte toujours sur une tension fraîche.
void energyBegin();   // seuils de la carte MPPT
void energyUpdate();  // coupure/rallumage des relais, alerte MPPT, composants I2C absents au boot
