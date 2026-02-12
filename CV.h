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

#ifndef CVH
#define CVH

#define FRAMEUC_GETPIXEL(u, v, f, r, g, b) {int o=(u+v*f->width)*f->channels; r=f->ucbuf[o]; g=f->ucbuf[o+1]; b=f->ucbuf[o+2]; }
#define FRAMEUC_PUTPIXEL(u, v, f, r, g, b) {int o=(u+v*f->width)*f->channels; f->ucbuf[o]=r; f->ucbuf[o+1]=g; f->ucbuf[o+2]=b; }

namespace CVEasy
{
	typedef struct
	{
	  unsigned char r, g, b;
	} OneColor_t;

        class FrameUC;

	class StructuringElement
   	{
          private:
            int width_pix, height_pix;
            int x0, y0;
            static const int cMAX_WIDTH = 10;
            static const int cMAX_HEIGHT = 10;
            bool bvActiveElements[cMAX_WIDTH][cMAX_HEIGHT];
          public:
            StructuringElement();
            void SetDefaultsRectangle(int width, int height);
            bool Dilate(FrameUC * fOrig, FrameUC * fDest);
	};

	class FrameUC
	{
		public:
		FrameUC(int w, int h, unsigned char * bufsrc, int _channels);
		~FrameUC();
		void clear();
		int width;
		int height;
		int channels;
		int iNumPixels;
		unsigned char * ucbuf;

	};

	class FrameF
	{
		public:
		FrameF(int w, int h, float * bufsrc, int _channels);
		~FrameF();
		void clear();
		int width;
		int height;
		int channels;
		int iNumPixels;
		float * fbuf;

	};

	void FrameUC3PutRedCross(int x, int y, FrameUC * f);
	void cornerHarris(FrameUC * src, FrameF * eigenv, double k);
	void ColorToGray(FrameUC * f, FrameUC * g);
	void FrameFloatToUChar3Chan(FrameF * f, FrameUC * fout);
	void PrintFrameFloat(FrameF * f);
	void FrameAbs(FrameF * f);
        void Sobel(FrameUC * src, FrameF * dst);

}




#endif


