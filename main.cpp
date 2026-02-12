//-----------------------------------------------------------------------
//
// This file is part of the SimpleV4L2 Project
//
//  by Amos Tibaldi - tibaldi at users.sourceforge.net
//
// http://sourceforge.net/projects/simplev4l2/
//
// http://simplev4l2.sourceforge.net/
//
//
// COPYRIGHT: http://www.gnu.org/licenses/gpl.html
//            COPYRIGHT-gpl-3.0.txt
//
//     The SimpleV4L2 Project
//         Simple V4L2 Grabber and RGB Buffer SSSE3 Optimized Video Player
//
//     Copyright (C) 2013 Amos Tibaldi
//
//     This program is free software: you can redistribute it and/or modify
//     it under the terms of the GNU General Public License as published by
//     the Free Software Foundation, either version 3 of the License, or
//     (at your option) any later version.
//
//     This program is distributed in the hope that it will be useful,
//     but WITHOUT ANY WARRANTY; without even the implied warranty of
//     MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//     GNU General Public License for more details.
//
//     You should have received a copy of the GNU General Public License
//     along with this program.  If not, see <http://www.gnu.org/licenses/>.
//
//-----------------------------------------------------------------------

#include <iostream>
#include <thread>
#include <mutex>
#include <vector>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <malloc.h>
#include <X11/Xatom.h>
#include <X11/Xutil.h>
#include <X11/extensions/Xrender.h>
#include <X11/extensions/Xcomposite.h>
#include <sstream>
#include <stdio.h>
#include <errno.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <libv4l2.h>
#include <libv4lconvert.h>
#include <sys/time.h>
#include <math.h>

#include <linux/videodev2.h>

#include "global-definitions.h"
#include "drone_models.h"
#include "SimpleV4L2.h"
#include "SXRWindow.h"
#include "CV.h"
#include "Algoritmo.h"
#include "loadpng.h"

using namespace SimpleV4L2Namespace;
using namespace XRTestNamespace::Windowing;
using namespace std;
using namespace CVEasy;
using namespace AlgoTrovaDrone;

struct timeval tv;
struct timezone tz;
unsigned int lastsec = -1;
unsigned int last_frame_counter = 0;
unsigned int frame_counter = 0;
int delta_frame_counter = 0;
bool bInPausaSequenza = false;

FrameUC * fTest = 0;
FrameF * fSobel = 0;
FrameUC * fSobel3 = 0;
FrameUC * theCVFrame = 0, * theCVGrayFrame = 0;
FrameF * fHarris = 0;
FrameUC * fGray = 0;
FrameUC * fGray2 = 0;
unsigned int MAX_HARRIS_CORNERS = 1000;
vector<int > vCornerX(MAX_HARRIS_CORNERS);
vector<int > vCornerY(MAX_HARRIS_CORNERS);

void print_time_statistics()
{
     lastsec = tv.tv_sec;
     cout << " sec=" << lastsec%60 << " ";
     int a = abs((int)frame_counter - (int)last_frame_counter);
     if(a>0) cout << "Hz=" << a;
     last_frame_counter = frame_counter; 
     fflush(stdout);
}

void thread_routine_for_gray_buffer()
{
	try
	{
	  fGray->clear();
	  ColorToGray(theCVFrame, fGray);
	  fHarris->clear();
	  cornerHarris(fGray, fHarris, 0.04);
          FrameAbs(fHarris);
          fGray2->clear();
	  FrameFloatToUChar3Chan(fHarris, fGray2);
          int c = 0;
	  vCornerX.clear();
          vCornerY.clear();
	  for(int j=10; j<fGray2->height-10; j++)
           for(int i=10; i<fGray2->width-10; i++) 
#define HARRIS_THRESHOLD (70)
            if((fGray2->ucbuf[3*(j*fGray2->width+i)]>HARRIS_THRESHOLD)||(fGray2->ucbuf[3*(j*fGray2->width+i)+1]>HARRIS_THRESHOLD)||(fGray2->ucbuf[3*(j*fGray2->width+i)+2]>HARRIS_THRESHOLD))
            {
              if(c<MAX_HARRIS_CORNERS)
              {
               vCornerX[c] = i;
               vCornerY[c] = j;
              }
             c++;
            }
	  for(int i=0; i<(c<MAX_HARRIS_CORNERS?c:MAX_HARRIS_CORNERS); i++)
          {
             FrameUC3PutRedCross(vCornerX[i], vCornerY[i], fGray2);
             FrameUC3PutRedCross(vCornerX[i], vCornerY[i], theCVFrame);
          }
          //cout << "Num-Harris-corners=" << c << endl; fflush(stdout);
	}
	catch(...)
	{
		cout << "EXCEPTION IN THREAD ROUTINE!" << endl;
		fflush(stdout);
	}
}

Algo * pAlgo = NULL;

unsigned char ra, ga, ba;
void pixel_cliccato_callback(int x, int y)
{
  FRAMEUC_GETPIXEL(x, y, pAlgo->fElab02, ra, ga, ba);
  printf("\npixel_cliccato_callback ->> RGB(%d,%d,%d)\n", ra, ga, ba);
}

int main(int argc, char **argv)
{
    cout << "SimpleV4L2 - tibaldi.amos@gmail.com - https://github.com/Amos-Tibaldi/SimpleV4L2" << endl;

    SXRWindow::Init();

    SXRWindow w(XPIX, YPIX, "Original image");
    SXRWindow wg(XPIX, YPIX, "Sobel, the norm");
    // SXRWindow wi(XPIX, YPIX, "test");
    SXRWindow wq(XPIX, YPIX, "Quadrati");
    SXRWindow wc(XPIX, YPIX, "Cluster");
    // SXRWindow wdifference (XPIX, YPIX, "Difference");

// wi.Resize(XPIX, YPIX);
// wdifference.Resize(XPIX, YPIX);
wc.Resize(XPIX, YPIX);
wq.Resize(XPIX, YPIX);
wg.Resize(XPIX/2, YPIX/2);
w.Resize(XPIX/2, YPIX/2);
// wi.Resize(XPIX*2, YPIX*2);



    theCVFrame = new FrameUC(XPIX, YPIX, 0, 3);
    fHarris = new FrameF(XPIX, YPIX, 0, 1);
    fGray = new FrameUC(XPIX, YPIX, 0, 1);
    fGray2 = new FrameUC(XPIX, YPIX, 0, 3);
    fSobel = new FrameF(XPIX, YPIX, 0, 2);
    fSobel3 = new FrameUC(XPIX, YPIX, 0, 3);
    theCVGrayFrame = new FrameUC(XPIX, YPIX, 0, 1);
    fTest = new FrameUC(XPIX, YPIX, 0, 3);

    //CSimpleV4L2 v(XPIX, YPIX, 0);

    //bool bRet = v.Init();

    //if(!bRet)
    {
      //  return -1;
    }

    //v.StartStreaming();

    for(; !SXRWindow::ShouldExit(); )
    {
	if(delta_frame_counter != 0)
	{
	  frame_counter += delta_frame_counter;
	  delta_frame_counter = 0;
	}
	ricarica_file:
	char thefilename[80];
	//sprintf(thefilename, "./../../images/%05d.raw",frame_counter+1);
        sprintf(thefilename, "./../../drone-3D-models/animations01/%04d.png",frame_counter+1);
	//FILE * ppf = fopen(thefilename, "rb");
        BITMAP * ppf = load_png(thefilename, NULL);
	if(!ppf){frame_counter = 0; goto ricarica_file;}

        int xoffset = 0;
        unsigned int bcopied;
        unsigned char * pdest;
        unsigned char * psrc;
        for(int i=0; i<ppf->h; i++)
         {
	    bcopied = 0;
	    pdest = &(theCVFrame->ucbuf[xoffset]);
	    xoffset += 3 * ppf->w;
	    psrc = ppf->line[i];
	    while(bcopied < 4 * ppf->w)
	    {
		*pdest++ = *psrc++;
		*pdest++ = *psrc++;
		*pdest++ = *psrc++;
		psrc++;
		bcopied +=4;
	    }
         }

	//fread((void*)theCVFrame->ucbuf, XPIX*YPIX*3, 1, ppf);
	release_bitmap(ppf); // fclose(ppf); 
        ppf=NULL;
        //if(v.NextFrame(theCVFrame->ucbuf))
        {
		gettimeofday(&tv, &tz);
		if(lastsec==-1)
		{
		   lastsec = tv.tv_sec;
		}
		else
		{
		  if(tv.tv_sec != lastsec)
		  {
		     //print_time_statistics();
		  }
		}
                if(!bInPausaSequenza)
                {
		  frame_counter++;
		  cout << ((frame_counter%10==0)?"x":".");
		  fflush(stdout);
                }
		

ColorToGray(theCVFrame, theCVGrayFrame);
Sobel(theCVGrayFrame, fSobel);
for(int i=0; i<XPIX; i++)for(int j=0; j<YPIX; j++)
{
unsigned char r, g, b;
unsigned long foffset = 2*(j*XPIX+i);
float G = std::max(0, std::min(255, (int)roundf(fSobel->fbuf[foffset])));
r = g = b = (unsigned char)G;
unsigned long offset = 3*(j*XPIX+i);
fSobel3->ucbuf[offset+0] = r;
fSobel3->ucbuf[offset+1] = g;
fSobel3->ucbuf[offset+2] = b;
}

                if(pAlgo)
                {
                  delete pAlgo;
                  pAlgo = NULL;
                }
                pAlgo = new Algo(theCVFrame, fSobel);
                DroneMatches theDM  = pAlgo->ProcessFrame();


		// thread threadObj(thread_routine_for_gray_buffer);
		// threadObj.join();



		// wg.UpdateWindowOnScreen(fGray2->ucbuf);
                //wi.UpdateWindowOnScreen(fTest->ucbuf);
                wg.UpdateWindowOnScreen(fSobel3->ucbuf);
                wq.UpdateWindowOnScreen(fTest->ucbuf);
		w.UpdateWindowOnScreen(theCVFrame->ucbuf);
                wc.UpdateWindowOnScreen(pAlgo->fElab02->ucbuf);
                // wdifference.UpdateWindowOnScreen(pAlgo->fDifference->ucbuf);
//{char file_name[30]; sprintf(file_name, "./images/%05d.raw", frame_counter);
//FILE * pf = fopen(file_name, "w+"); fwrite((void*)theCVFrame->ucbuf, XPIX*YPIX*3, 1, pf); fclose(pf);}


       }

       SXRWindow::ShortManagementRoutine();
    }

    //v.StopStreaming();

    //v.Reset();

    delete theCVFrame;
    theCVFrame = 0;
    delete fHarris;
    fHarris = 0;
    delete fGray;
    fGray = 0;
    delete fGray2;
    fGray2 = 0;

    return 0;
}




