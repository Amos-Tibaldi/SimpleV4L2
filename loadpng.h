/* loadpng.h */
#ifndef _included_loadpng_h_
#define _included_loadpng_h_

#ifdef __cplusplus
extern "C" {
#endif


#define AL_CONST const

/* Overkill :-) */
#define LOADPNG_VERSION		1
#define LOADPNG_SUBVERSION	1
#define LOADPNG_VERSIONSTR	"1.1"

typedef struct
{
   unsigned char * line[1000];
   int h, w, color_depth;
} BITMAP;

typedef struct
{
  unsigned char r, g, b;
} RGB;

#define PALETTE RGB *

/* Screen gamma value.  Default is -1, which chooses either:
 *  1) Get environment variable SCREEN_GAMMA
 *  2) Use the default of 2.2
 */
extern double _png_screen_gamma;


/* Choose zlib compression level for saving file.
 * Default is Z_BEST_COMPRESSION.
 */
extern int _png_compression_level;


/* Load a PNG from disk. */
BITMAP *load_png(AL_CONST char *filename, RGB *pal);

/* Load a PNG from memory. */
BITMAP *load_memory_png(AL_CONST void *buffer, int buffer_size, RGB *pal);

/* Save a bitmap to disk in PNG format. */
int save_png(AL_CONST char *filename, BITMAP *bmp, AL_CONST RGB *pal);

void release_bitmap(BITMAP * p);


#ifdef __cplusplus
}
#endif

#endif /* _included_loadpng_h */
