#include <iostream>
#include <thread>
#include <vector>
#include <mutex>
#include <climits>
#include <math.h>
#include <string.h>

#include "global-definitions.h"
#include "drone_models.h"
#include "CV.h"
#include "Algoritmo.h"


using namespace std;
using namespace CVEasy;

extern DroneModel_t gimp_image01;
extern DroneModel_t gimp_image02;
extern DroneModel_t gimp_image03;
extern DroneModel_t gimp_image04;
extern unsigned int MAX_HARRIS_CORNERS;
extern FrameUC * fTest;

FrameUC * fTestDilatato;

namespace AlgoTrovaDrone
{

Algo::Algo(FrameUC * _fOrig3, FrameF * _fSob)
{
  fOrig3 = _fOrig3;
  fSob = _fSob;
  fElab02 = new FrameUC(fOrig3->width, fOrig3->height, 0, 3);
  fTestDilatato = new FrameUC(fOrig3->width, fOrig3->height, 0, 3);
  // fDifference = new FrameUC(fOrig3->width, fOrig3->height, 0, 3);
}

Algo::~Algo()
{
  delete fTestDilatato;
  fTestDilatato = NULL;
  delete fElab02;
  fElab02 = NULL;
  // delete fDifference;
  // fDifference = NULL;
}

bool Algo::thresholding_basso_livello(FrameUC * f, float threshold)
{
    if(f->channels != 3) return false;
    for(int i=0; i<f->width; i++)
    {
      for(int j=0; j<f->height; j++)
      {
	unsigned char r, g, b;
	unsigned long foffset = 2*(j*XPIX+i);
	float G = std::max(0, std::min(255, (int)roundf(fSob->fbuf[foffset])));
	if(G<threshold){G = 0.0f;}
	r = g = b = (unsigned char)G;
	unsigned long offset = 3*(j*XPIX+i);
	f->ucbuf[offset+0] = r;
	f->ucbuf[offset+1] = g;
	f->ucbuf[offset+2] = b;
      }
    }
    return true;
}

bool Algo::CorrelaModelliDrone(FrameUC * f, DroneModel_t & dm, int iZoomDrone)
{
  int offsetorig, offsetmodel;
  float correlation;
  if((f->channels!=3)||(dm.bytes_per_pixel!=3)) return false;
  for(int i=0; i<f->width-iZoomDrone*dm.width-iZoomDrone; i+=iZoomDrone)
  {
    for(int j=0; j<f->height-iZoomDrone*dm.height-iZoomDrone; j+=iZoomDrone)
    {
      correlation = 0.0f;
      for(int h=0; h<dm.width; h++)
      {
        for(int k=0; k<dm.height; k++)
        {
          offsetmodel = (h+k*dm.width)*dm.bytes_per_pixel;
          float lm = dm.pixel_data[offsetmodel];
          for(int a=0; a<iZoomDrone; a++)
            for(int b=0; b<iZoomDrone; b++)
            {
               offsetorig = ((i+h+a)+(j+k+b)*f->width)*f->channels;
	       float lo = f->ucbuf[offsetorig];
	       if((lm>GRAYLEVEL_THRESHOLDING_FOR_CORRELATION)&&(lo>=GRAYLEVEL_THRESHOLDING_FOR_CORRELATION))
		    correlation += lm*lo;
            }
        }
      }
      correlation /= dm.width*dm.height*iZoomDrone*iZoomDrone;
      // printf("\nCORR[Z%02d]=%f at (%d;%d)\n", iZoomDrone, correlation, i, j);
      if(correlation >= 1750.0f) // 1400.0f) // 1700.0f)
      {
        printf("\n\t\tCORR[Z%02d]=%f at (%d;%d)\n", iZoomDrone, correlation, i, j);
	DroneMatch_t dmatch;
        dmatch.x = i;
        dmatch.y = j;
        dmatch.iZoom = iZoomDrone;
        dmatch.model = dm;
	mDroneMatches.lock();
        theDroneMatches.push_back(dmatch);
	mDroneMatches.unlock();
      }
    }
  }
  return true;
}

void Algo::DrawMatch(FrameUC * f, DroneMatch_t dm)
{
    int offsetorig, offsetmodel, glevelmodel;
    if((f->channels!=3)||(dm.model.bytes_per_pixel!=3)) return;
    for(int i=0; i<dm.model.width; i++)
    {
      for(int j=0; j<dm.model.height; j++)
      {
	offsetorig = ((dm.x+dm.iZoom*i)+(dm.y+dm.iZoom*j)*f->width)*f->channels;
	offsetmodel = (i+j*dm.model.width)*dm.model.bytes_per_pixel;
        glevelmodel = dm.model.pixel_data[offsetmodel+0];
        if(glevelmodel > GRAYLEVEL_THRESHOLDING_FOR_DRAWING_MODELS)
        {
		f->ucbuf[offsetorig+0] = glevelmodel;
		for(int h=0; h<dm.iZoom; h++)
		{
		  for(int k=0; k<dm.iZoom; k++)
		  {
		    offsetorig = ((dm.x+dm.iZoom*i+h)+(dm.y+dm.iZoom*j+k)*f->width)*f->channels;
		    f->ucbuf[offsetorig+0] = glevelmodel;
		    //f->ucbuf[offsetorig+1] = dm.pixel_data[offsetmodel+1]; ???
		    //f->ucbuf[offsetorig+2] = dm.pixel_data[offsetmodel+2]; ???
		  }
		}
        }
      }
    }
}

#define MAX_CLUSTERS_OVERALL 30
#define MAX_CLUSTER_ELEMENTS_IN_SINGLE_CLUSTER 100000
#define MAX_COLORI_PALETTE_CLUSTER MAX_CLUSTERS_OVERALL

class CPaletteColoriPerClusters
{
  public:
  CPaletteColoriPerClusters()
  {
vColors[0].r = 30; vColors[0].g = 200; vColors[0].b = 150;
vColors[1].r = 80; vColors[1].g = 130; vColors[1].b = 170;
vColors[2].r = 90; vColors[2].g = 30; vColors[2].b = 80;
vColors[3].r = 45; vColors[3].g = 160; vColors[3].b = 30;
vColors[4].r = 180; vColors[4].g = 22; vColors[4].b = 35;
vColors[5].r = 220; vColors[5].g = 210; vColors[5].b = 0;
vColors[6].r = 0; vColors[6].g = 75; vColors[6].b = 118;
vColors[7].r = 15; vColors[7].g = 93; vColors[7].b = 240;
vColors[8].r = 130; vColors[8].g = 120; vColors[8].b =177;
vColors[9].r = 75; vColors[9].g = 70; vColors[9].b = 240;
vColors[10].r = 92; vColors[10].g = 13; vColors[10].b = 218;
vColors[11].r = 83; vColors[11].g = 40; vColors[11].b = 200;
vColors[12].r = 39; vColors[12].g = 79; vColors[12].b = 142;
vColors[13].r = 48; vColors[13].g = 65; vColors[13].b = 189;
vColors[14].r = 192; vColors[14].g = 40; vColors[14].b = 31;
vColors[15].r = 44; vColors[15].g = 147; vColors[15].b = 198;
vColors[16].r = 150; vColors[16].g = 180; vColors[16].b = 190;
vColors[17].r = 160; vColors[17].g = 30; vColors[17].b = 249;
vColors[18].r = 255; vColors[18].g = 100; vColors[18].b = 87;
vColors[19].r = 135; vColors[19].g = 22; vColors[19].b = 89;
vColors[20].r = 99; vColors[20].g = 77; vColors[20].b = 207;
vColors[21].r = 18; vColors[21].g = 131; vColors[21].b = 191;
vColors[22].r = 210; vColors[22].g = 255; vColors[22].b = 101;
vColors[23].r = 140; vColors[23].g = 182; vColors[23].b = 7;
vColors[24].r = 200; vColors[24].g = 9; vColors[24].b = 103;
vColors[25].r = 118; vColors[25].g = 149; vColors[25].b = 111;
vColors[26].r = 68; vColors[26].g = 41; vColors[26].b = 189;
vColors[27].r = 149; vColors[27].g = 3; vColors[27].b = 214;
vColors[28].r = 172; vColors[28].g = 39; vColors[28].b = 47;
vColors[29].r = 184; vColors[29].g = 106; vColors[29].b = 108;
  }
  OneColor_t vColors[MAX_COLORI_PALETTE_CLUSTER];
  int iMaxColors = MAX_COLORI_PALETTE_CLUSTER;
};

CPaletteColoriPerClusters laPalette;

typedef struct
{
   int u, v;
} ClusterElement_t;

class CCluster
{
public:
  CCluster()
  {
    iNumElements = 0;
    iLabelID = -1;
  }
  ClusterElement_t vce[MAX_CLUSTER_ELEMENTS_IN_SINGLE_CLUSTER];
  int iNumElements;
  int iLabelID;
};

vector<CCluster* > vecClust(MAX_CLUSTERS_OVERALL);

#define MAX_PIXEL_WIDTH_MAPPA_COLORE 1000
#define MAX_PIXEL_HEIGHT_MAPPA_COLORE 1000
#define NUM_BYTES_IN_MAPPA_COLORE (MAX_PIXEL_WIDTH_MAPPA_COLORE*MAX_PIXEL_HEIGHT_MAPPA_COLORE)
#define MAPPA_PUTPIXEL(u, v, m, xpixwidth, p) {int o=u+v*xpixwidth; m[o] = p;}
#define MAPPA_GETPIXEL(u, v, m, xpixwidth, p) {int o=u+v*xpixwidth; p = m[o];}

enum
{
   no_verde = 0,
   verde    = 1,
} eValoriMappaColoreVerde;

bool ID_presente[MAX_CLUSTERS_OVERALL];
int ID_presenti_in_sequenza[MAX_CLUSTERS_OVERALL];

int conta_cluster_IDs_differenti(unsigned char * labels, int xpixmappa, int ypixmappa)
{
  long lPix;
  for(int i=0; i<MAX_CLUSTERS_OVERALL; i++)
  {
    ID_presente[i] = false;
    ID_presenti_in_sequenza[i] = -1;
  }
  for(int i=0; i<xpixmappa; i++)
  {
    for(int j=0; j<ypixmappa; j++)
    {
       lPix = labels[i+j*xpixmappa];
       if(lPix != 0)
       {
	  ID_presente[lPix] = true;
       }
    }
  }
  int conta_ID = 0;
  for(int i=0; i<MAX_CLUSTERS_OVERALL; i++)
    if(ID_presente[i])
    {
      ID_presenti_in_sequenza[conta_ID] = i;
      conta_ID++;
    }
  if(conta_ID > MAX_CLUSTERS_OVERALL)
  {
    printf("\nconta_ID=%d > %d, scarto clusterizzazione frame...\n", conta_ID, MAX_CLUSTERS_OVERALL);
    return -1;
  }
  return conta_ID;
}

void crea_classi_cluster(unsigned char * labels, int xpixmappa, int ypixmappa, int iNumCluster)
{
  long lPix;
  CCluster * pCCluster;
  for(int i=0; i<iNumCluster; i++)
  {
    pCCluster = new CCluster();
    pCCluster->iLabelID = ID_presenti_in_sequenza[i];
    vecClust.push_back(pCCluster);
  }
  for(int i=0; i<xpixmappa; i++)
  {
    for(int j=0; j<ypixmappa; j++)
    {
       lPix = labels[i+j*xpixmappa];
       if(lPix != 0)
       {
          vector<CCluster* >::iterator iter;
          for(iter = vecClust.begin(); iter != vecClust.end(); iter++)
          {
             pCCluster = *iter;
             if(pCCluster->iLabelID == lPix)
             {
	       pCCluster->vce[pCCluster->iNumElements].u = i;
	       pCCluster->vce[pCCluster->iNumElements].v = j;
	       pCCluster->iNumElements++;
             }
          }
       }
    }
  }
}

int py_xdim, py_ydim;
int offset;
int assigned_ids[256]; // = 0 (not assigned)   = 1 (assigned)
int assigned_ids_counter[256];
unsigned char * labels;

/* collapse the second id (b) to the first id (a) */
void collapse_ids(char a, char b, unsigned char * labels){
  int x_py, y_py;
  if(a==b) return;
  for(y_py = 0; y_py < py_ydim; y_py++)
    for(x_py = 0; x_py < py_xdim; x_py++)
      if(labels[y_py*py_xdim+x_py]==b)
	labels[y_py*py_xdim+x_py] = a;
  return;
}

void recursively_assign_labels(int x, int y, int id, unsigned char * labels, unsigned char * pyramid, int * assigned_ids_counter){
  int where;
  if(id - 1 >= MAX_CLUSTERS_OVERALL) return;
  if((x<0)||(x>py_xdim-2)||(y<0)||(y>py_ydim-2)) return;
  where = y*py_xdim+x; // here
  if(pyramid[where]!=verde) return;
  labels[where] = id;
  assigned_ids_counter[id]++;

  if(x+1<=py_xdim-2){ // you can go right
    where = y*py_xdim+x+1; //right
    if(pyramid[where]==verde){
      if(labels[where]==0) recursively_assign_labels(x+1, y, id, labels, pyramid, assigned_ids_counter);
      else collapse_ids(id, labels[where], labels);
    }
  } // end you can go right
  if(x-1>=0){ // you can go left
    where = y*py_xdim+x-1; //left
    if(pyramid[where]==verde){
      if(labels[where]==0) recursively_assign_labels(x-1, y, id, labels, pyramid, assigned_ids_counter);
      else collapse_ids(id, labels[where], labels);
    }
  } // end you can go left
  if(y-1>=0){ // you can go up only
    where = (y-1)*py_xdim+x; // up only
    if(pyramid[where]==verde){
      if(labels[where]==0) recursively_assign_labels(x, y-1, id, labels, pyramid, assigned_ids_counter);
      else collapse_ids(id, labels[where], labels);
    }
  }
  if(y+1<=py_ydim-2){ // you can go down only
    where = (y+1)*py_xdim+x; // down only
    if(pyramid[where]==verde){
      if(labels[where]==0) recursively_assign_labels(x, y+1, id, labels, pyramid, assigned_ids_counter);
      else collapse_ids(id, labels[where], labels);
    }
  }
  return;
}
/* end recursively_assign_labels */

bool verifica_mappa_sia_interamente_etichettata(unsigned char * mappa, int xpixmappa, int ypixmappa, unsigned char * etichette)
{
//int iNumEtichetteInFrame = 0;
  int theOffsetMappa;
  for(int i=0; i<xpixmappa; i++)
  {
    for(int j=0; j<ypixmappa; j++)
    {
      theOffsetMappa = i+j*xpixmappa;
      //if(etichette[theOffsetMappa]!=0) iNumEtichetteInFrame++;
      if((mappa[theOffsetMappa]==verde)&&(etichette[theOffsetMappa]==0))
      {
        printf("\nErrore etichettatura mappa (%d;%d)\n", i, j);
        return false;
      }
    }
  }
//printf("\niNumEtichetteInFrame=%d\n", iNumEtichetteInFrame);
  return true;
}

void verifica_cluster_siano_interamente_disegnati(unsigned char * mappa, int xpixmappa, int ypixmappa, FrameUC * pFrm)
{
  unsigned char ucr, ucg, ucb;
  int theOffsetMappa;
  for(int i=0; i<xpixmappa; i++)
  {
    for(int j=0; j<ypixmappa; j++)
    {
      theOffsetMappa = i+j*xpixmappa;
      FRAMEUC_GETPIXEL(i, j, pFrm, ucr, ucg, ucb);
      if((mappa[theOffsetMappa]==verde)&&(!((ucr!=0)||(ucg!=0)||(ucb!=0))))
      {
        printf("\nErrore disegno cluster (%d;%d)\n", i, j);
        return false;
      }
    }
  }
  return true;
}

bool clusterizza_verde_in_mappa(unsigned char * mappa, int xpixmappa, int ypixmappa, int * piNumClusters) // ritorna il valore di successo...
{
  int iThePixel;
  for(int i=0; i<256; i++){ assigned_ids[i] = 0; assigned_ids_counter[i] = 0; }
  labels = malloc(xpixmappa * ypixmappa);
  memset((void*)labels, 0, xpixmappa * ypixmappa);
  py_xdim = xpixmappa;
  py_ydim = ypixmappa;
  int last_id_assigned = 1;
  for(int y_pyramid = 0; y_pyramid < py_ydim-1; y_pyramid++)
    for(int x_pyramid = 0; x_pyramid < py_xdim-1; x_pyramid++)
    {
      offset = y_pyramid*py_xdim+x_pyramid;
      if((mappa[offset]==verde)&&(labels[offset]==0)){
	for(;assigned_ids[last_id_assigned]; last_id_assigned++);
	labels[offset] = last_id_assigned++;
        if(last_id_assigned > MAX_CLUSTERS_OVERALL-1){ 
          // printf("\n %s - too much id# labels assigned (max 30)\n", __FILE__); 
           return false; 
         }
	assigned_ids[labels[offset]] = 1;
	recursively_assign_labels(x_pyramid, y_pyramid, labels[offset], labels, mappa, assigned_ids_counter);
      }
    } // end foreach pyramid's element

  * piNumClusters = conta_cluster_IDs_differenti(labels, xpixmappa, ypixmappa);
printf(" nClust=%d ", * piNumClusters);
  if(*piNumClusters == -1) return false;
  crea_classi_cluster(labels, xpixmappa, ypixmappa, *piNumClusters);
   free(labels);
  return true;
}

bool verde_riconosciuto(unsigned char r_, unsigned char g_, unsigned char b_)
{
#define DELTA_COLORE_RICONOSCIMENTO (100)
  if((r_<DELTA_COLORE_RICONOSCIMENTO)&&(g_>255-DELTA_COLORE_RICONOSCIMENTO)&&(b_<DELTA_COLORE_RICONOSCIMENTO))
   return true;
  return false;
}

typedef struct
{
  int x1, y1, x2, y2, area;
  bool bValid;
} BoundingBox_t;

BoundingBox_t vBoundingBox[MAX_CLUSTERS_OVERALL];

int iContaBBValidi = 0;

void trova_bounding_box_cluster(CCluster * pClust, BoundingBox_t * pbb)
{
   pbb->x1 = INT_MAX;
   pbb->y1 = INT_MAX;
   pbb->x2 = INT_MIN;
   pbb->y2 = INT_MIN;
   pbb->area = -1;
   for(int i=0; i<pClust->iNumElements; i++)
   {
      int x = pClust->vce[i].u;
      int y = pClust->vce[i].v;
      if(x<pbb->x1) pbb->x1 = x;
      if(x>pbb->x2) pbb->x2 = x;
      if(y<pbb->y1) pbb->y1 = y;
      if(y>pbb->y2) pbb->y2 = y;
   }
   pbb->area = (pbb->x2 - pbb->x1 + 1)*(pbb->y2 - pbb->y1 + 1);
#define BOUNDING_BOX_MIN_AREA_IN_PIXELS (3000)
   if(pbb->area >= BOUNDING_BOX_MIN_AREA_IN_PIXELS)
   {
     pbb->bValid = true;
     iContaBBValidi++;
   }
   else
   {
     pbb->bValid = false;
   }
}

unsigned char r, g, b;
unsigned char r2, g2, b2;
int colore_estratto_da_mappa;

unsigned char mappa_colore_verde[NUM_BYTES_IN_MAPPA_COLORE]; // 0 ::= no_verde, 1 ::= verde, ecc...

DroneMatches Algo::ProcessFrame()
{
  try
  {
    //theDroneMatches.erase(theDroneMatches.begin(), theDroneMatches.end());

    //if(thresholding_basso_livello(fTest, GRAYLEVEL_THRESHOLDING))
    {
      memset((void*)mappa_colore_verde, no_verde, NUM_BYTES_IN_MAPPA_COLORE);
//int iNumPixOnInMappa = 0;
      for(int i=0; i<fOrig3->width; i++)
      {
        for(int j=0; j<fOrig3->height; j++)
        {
           FRAMEUC_GETPIXEL(i, j, fOrig3, r, g, b)
//printf(" green=%d ", g);
           if(verde_riconosciuto(r, g, b))
           {
		MAPPA_PUTPIXEL(i, j, mappa_colore_verde, (fOrig3->width), verde)
  //              iNumPixOnInMappa++;
           }
           else
           {
		MAPPA_PUTPIXEL(i, j, mappa_colore_verde, (fOrig3->width), no_verde)
           }
        }
      }
//printf("\niNumPixOnInMappa=%d\n", iNumPixOnInMappa);
      memset((void*)fTest->ucbuf, 0, fTest->iNumPixels*fTest->channels);
      for(int i=0; i<fOrig3->width; i++)
      {
        for(int j=0; j<fOrig3->height; j++)
        {
           MAPPA_GETPIXEL(i, j, mappa_colore_verde, (fOrig3->width), colore_estratto_da_mappa)
           if(colore_estratto_da_mappa == verde)
           {
              FRAMEUC_PUTPIXEL(i, j, fTest, 0, 255, 0) // saturo il verde al valore esatto...
           }
           else
           {
		// ...
           }
        }
      }
      int iNumClustTot = -1;
      vector<CCluster* >::iterator it;
      for(it=vecClust.begin(); it<vecClust.end(); it++)
      {
        CCluster * ptr = *it;
        if(ptr) delete ptr;
      }
      vecClust.erase(vecClust.begin(), vecClust.end());
      bool bCreatiCluster = clusterizza_verde_in_mappa(mappa_colore_verde, fOrig3->width, fOrig3->height, &iNumClustTot);

      int iAreaMaxBB1 = -1, iAreaMaxBB2 = -1, iIdxBBAreaMax1 = -1, iIdxBBAreaMax2 = -1;

      if((bCreatiCluster)&&(iNumClustTot > 0))
      {

        iContaBBValidi = 0;
        int iCounterCluster = 0;
        vector<CCluster* >::iterator itr;
        for(itr=vecClust.begin(); itr<vecClust.end(); itr++)
        {
           CCluster * cclust = * itr;
           if(iCounterCluster < MAX_CLUSTERS_OVERALL)
           {
	     trova_bounding_box_cluster(cclust, &(vBoundingBox[iCounterCluster]));
           }
           else printf("\nErroreGenerico01\n");
           iCounterCluster++;
        }
        // trovo i due piu' grandi bounding box clusterizzati (etichettati e validi) nell'immagine... (se vi sono piu' di due BoundingBox (BB))
        if(iContaBBValidi>2)
        {
           int i;
	   for(i=0; i<iNumClustTot; i++)
	   {
	      if((vBoundingBox[i].bValid)&&(vBoundingBox[i].area > iAreaMaxBB1))
	      {
	         iAreaMaxBB1 = vBoundingBox[i].area;
	         iIdxBBAreaMax1 = i;
	      }
	   }
	   for(int i=0; i<iNumClustTot; i++)
	   {
	      if((vBoundingBox[i].bValid)&&(vBoundingBox[i].area != iAreaMaxBB1)&&(vBoundingBox[i].area > iAreaMaxBB2))
	      {
	         iAreaMaxBB2 = vBoundingBox[i].area;
	         iIdxBBAreaMax2 = i;
	      }
	   }
        }
        else
        {
           if(iContaBBValidi == 2)
           {
             // printf("\na0=%d a1=%d\n", vBoundingBox[0].area, vBoundingBox[1].area);
             int i1, i2;
             for(i1=0; !vBoundingBox[i1].bValid; i1++);
             for(i2=i1+1; !vBoundingBox[i2].bValid; i2++);
             if(vBoundingBox[i1].area > vBoundingBox[i2].area)
             {
               iAreaMaxBB1 = vBoundingBox[i1].area;
               iIdxBBAreaMax1 = i1;
               iAreaMaxBB2 = vBoundingBox[i2].area;
               iIdxBBAreaMax2 = i2;
             }
             else
             {
               iAreaMaxBB1 = vBoundingBox[i2].area;
               iIdxBBAreaMax1 = i2;
               iAreaMaxBB2 = vBoundingBox[i1].area;
               iIdxBBAreaMax2 = i1;
             }
           }
           if(iContaBBValidi == 1)
           {
             int iValid;
             for(iValid=0; !vBoundingBox[iValid].bValid; iValid++);
             iAreaMaxBB1 = vBoundingBox[iValid].area;
             iIdxBBAreaMax1 = iValid;
           }
        }
      }

      verifica_mappa_sia_interamente_etichettata(mappa_colore_verde, fOrig3->width, fOrig3->height, labels);

      memset((void*)fElab02->ucbuf, 0, fElab02->iNumPixels*fElab02->channels);
      if((bCreatiCluster)&&(iNumClustTot > 0)&&(iNumClustTot < MAX_CLUSTERS_OVERALL))
      {
        int iCounterCluster = 0;
        vector<CCluster* >::iterator itr;
        for(itr=vecClust.begin(); itr<vecClust.end(); itr++)
        {  // colora ogni cluster di un colore diverso...
           CCluster * cclust = * itr;
           for(int i=0; i<cclust->iNumElements; i++)
           {
               FRAMEUC_PUTPIXEL((cclust->vce[i].u), (cclust->vce[i].v), (fElab02), (laPalette.vColors[iCounterCluster].r), 
					(laPalette.vColors[iCounterCluster].g), (laPalette.vColors[iCounterCluster].b));
           }
           iCounterCluster++;
        }

        verifica_cluster_siano_interamente_disegnati(mappa_colore_verde, fOrig3->width, fOrig3->height, fElab02);

        // inizio disegno dei due piu' grandi bounding box
        // printf("\niAreaMaxBB1(%d) iAreaMaxBB2(%d)\n", iAreaMaxBB1, iAreaMaxBB2);
        if(iAreaMaxBB1 != -1)
        {
		for(int i=vBoundingBox[iIdxBBAreaMax1].x1; i<=vBoundingBox[iIdxBBAreaMax1].x2; i++)
		{
		   FRAMEUC_PUTPIXEL((i), (vBoundingBox[iIdxBBAreaMax1].y1), (fElab02), 255, 0, 0)
		   FRAMEUC_PUTPIXEL((i), (vBoundingBox[iIdxBBAreaMax1].y2), (fElab02), 255, 0, 0)
		}
		for(int j=vBoundingBox[iIdxBBAreaMax1].y1; j<=vBoundingBox[iIdxBBAreaMax1].y2; j++)
		{
		   FRAMEUC_PUTPIXEL((vBoundingBox[iIdxBBAreaMax1].x1), (j), (fElab02), 255, 0, 0) 
		   FRAMEUC_PUTPIXEL((vBoundingBox[iIdxBBAreaMax1].x2), (j), (fElab02), 255, 0, 0)
		}
        }
        if(iAreaMaxBB2 != -1)
        {
		for(int i=vBoundingBox[iIdxBBAreaMax2].x1; i<=vBoundingBox[iIdxBBAreaMax2].x2; i++)
		{
		   FRAMEUC_PUTPIXEL((i), (vBoundingBox[iIdxBBAreaMax2].y1), (fElab02), 255, 0, 0)
		   FRAMEUC_PUTPIXEL((i), (vBoundingBox[iIdxBBAreaMax2].y2), (fElab02), 255, 0, 0)
		}
		for(int j=vBoundingBox[iIdxBBAreaMax2].y1; j<=vBoundingBox[iIdxBBAreaMax2].y2; j++)
		{
		   FRAMEUC_PUTPIXEL((vBoundingBox[iIdxBBAreaMax2].x1), (j), (fElab02), 255, 0, 0) 
		   FRAMEUC_PUTPIXEL((vBoundingBox[iIdxBBAreaMax2].x2), (j), (fElab02), 255, 0, 0)
		}
        }
        // fine disegno dei due piu' grandi bounding box

        // for(int i=0; i<fOrig3->width; i++) for(int j=0; j<fOrig3->height; j++)
        // {
        //    FRAMEUC_GETPIXEL(i, j, fElab02, r, g, b)
        //    FRAMEUC_GETPIXEL(i, j, fTest, r2, g2, b2)
        //   FRAMEUC_PUTPIXEL(i, j, fDifference, (r2 - r), (g2 - g), (b2 - b))
        // }

      } // END - if((bCreatiCluster)&&(iNumClust > 0)){

      /*StructuringElement se;
      se.SetDefaultsRectangle(4, 4);
      se.Dilate(fTest, fTestDilatato);
      memcpy((void*)fTest->ucbuf, (void*)fTestDilatato->ucbuf, fTest->iNumPixels * fTest->channels);
      */
      
      /*thread t1(&Algo::CorrelaModelliDrone, this, ref(fTest), ref(gimp_image01), 2);
      thread t2(&Algo::CorrelaModelliDrone, this, ref(fTest), ref(gimp_image01), 4);
      thread t3(&Algo::CorrelaModelliDrone, this, ref(fTest), ref(gimp_image01), 5);

      thread t4(&Algo::CorrelaModelliDrone, this, ref(fTest), ref(gimp_image02), 2);
      thread t5(&Algo::CorrelaModelliDrone, this, ref(fTest), ref(gimp_image02), 4);
      thread t6(&Algo::CorrelaModelliDrone, this, ref(fTest), ref(gimp_image02), 5);

      thread t7(&Algo::CorrelaModelliDrone, this, ref(fTest), ref(gimp_image03), 2);
      thread t8(&Algo::CorrelaModelliDrone, this, ref(fTest), ref(gimp_image03), 4);
      thread t9(&Algo::CorrelaModelliDrone, this, ref(fTest), ref(gimp_image03), 5);

      thread t10(&Algo::CorrelaModelliDrone, this, ref(fTest), ref(gimp_image04), 2);
      thread t11(&Algo::CorrelaModelliDrone, this, ref(fTest), ref(gimp_image04), 4);
      thread t12(&Algo::CorrelaModelliDrone, this, ref(fTest), ref(gimp_image04), 5);
*/
    /*  t1.join();
      t2.join();
      t3.join();
      t4.join();
      t5.join();
      t6.join();
      t7.join();
      t8.join();
      t9.join();
      t10.join();
      t11.join();
      t12.join();

      DroneMatches::iterator itr;
      for(itr = theDroneMatches.begin(); itr < theDroneMatches.end(); itr++)
      {
        DrawMatch(fTest, *itr);
      }
*/
    }
  }
  catch(...)
  {
    printf("Exception in Algo::ProcessFrame()\n");
    return theDroneMatches;
  }
  return theDroneMatches;
}

} // namespace AlgoTrovaDrone


