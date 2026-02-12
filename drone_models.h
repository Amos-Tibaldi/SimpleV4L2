#ifndef DRONE_MODELS_H
#define DRONE_MODELS_H

typedef struct theDroneModel
  {
	  unsigned int 	 width;
	  unsigned int 	 height;
	  unsigned int 	 bytes_per_pixel;
	  unsigned char	 * pixel_data;
   }DroneModel_t;



#endif
