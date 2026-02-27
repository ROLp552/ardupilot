// user defined variables

// example variables used in Wii camera testing - replace with your own
// variables
#ifdef USERHOOK_VARIABLES
/*
#if WII_CAMERA == 1
WiiCamera           ircam;
int                 WiiRange=0;
int                 WiiRotation=0;
int                 WiiDisplacementX=0;
int                 WiiDisplacementY=0;
#endif  // WII_CAMERA
*/
bool flag_z=false, flag_xy=false;
//float  a_roll, a_pitch, a_yaw, giro_x,giro_y,giro_z;
float T=0,ref_ant=0;
uint8_t seg3=0, indice=0;
Vector2f refaux; // time_trajectory
uint8_t refx_obs[55]={4,4,4,3,7,13,19,25,31,36,30,29,36,43,52,61,69,76,82,88,94,100,106,110,110,110,110,110,110,106,102,105,109,115,122,131,140,149,158,165,161,162,171,180,188,197,198,195,197,191,192,193,187,188,188};
int8_t refy_obs[55]={0,0,0,-2,-9,-3,0,0,0,-4,-11,-18,-24,-28,-30,-29,-27,-22,-16,-9,-3,0,0,0,0,0,0,0,0,-4,-8,-7,-15,-22,-28,-31,-32,-30,-26,-20,-22,-28,-31,-32,-31,-28,-23,-25,-33,-28,-31,-38,-32,-33,-33};
LowPassFilterFloat low_pass_filter;

#endif  // USERHOOK_VARIABLES


