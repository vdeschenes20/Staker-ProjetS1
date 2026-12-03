#include "Sonar.h"
#include "DelRGB.h"
#include "ServoPince.h"

void mesureSonar(float p_distance, bool &ObjetDansPince, bool &DepotPret) {
  if (!ObjetDansPince && p_distance > 0 && p_distance <= FermetureCanette) { // Prise de la canette 
    ObjetDansPince = true;
    
    //set_DELrgb_color(255, 255, 0);
    pince.write(angleFerme);
    Serial.println("Objet dans la pince");
  }
  else if (ObjetDansPince && DepotPret && p_distance > 0 && p_distance <= FermetureCanette) { // Dépot de la canette
    //set_DELrgb_color(255, 255, 0);
    ObjetDansPince = false ;
    pince.write(angleFerme);
    Serial.println("Dépot de l'objet");
  }
  else if (!ObjetDansPince && p_distance > 0 && p_distance <= DistOuverture) { // Près de l'entrepot
    //set_DELrgb_color(255, 255, 0);
    pince.write(angleOuvert);
    Serial.println("Entrepot détecté : Pince ouverte");
  }
  else if (ObjetDansPince && (p_distance == 0 || p_distance > DistOuverture)) { // Loin de tout
    ObjetDansPince = true;
    DepotPret = true ;
    Serial.println("Clear!");
    //set_DELrgb_color(0, 0, 255);
    pince.write(angleFerme);
    Serial.println("Pince fermee");
  }
}