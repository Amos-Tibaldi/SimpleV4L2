#ifndef ALGORITMO_H
#define ALGORITMO_H

namespace AlgoTrovaDrone
{

  using namespace CVEasy;
  using namespace std;

  

  typedef struct
  {
    int x;
    int y;
    int iZoom;
    DroneModel_t model;
  } DroneMatch_t;

  typedef vector<DroneMatch_t > DroneMatches;

    class Algo
    {
      public:
        Algo(FrameUC * fOrig3, FrameF * fSob);
        ~Algo();
        DroneMatches ProcessFrame();

        FrameUC * fElab02; // , * fDifference;
      private:
        FrameUC * fOrig3;
        FrameF * fSob;
        DroneMatches theDroneMatches;
        mutex mDroneMatches;

        bool CorrelaModelliDrone(FrameUC * f, DroneModel_t & dm, int iZoomDrone);
        bool thresholding_basso_livello(FrameUC * f, float threshold);
        void DrawMatch(FrameUC * f, DroneMatch_t dm);
        
    };

    

}





#endif

