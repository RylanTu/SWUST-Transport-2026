/* Inserted together with real main.c raw-material functions. */
static float raw_push[8],raw_yaw[8];static int raw_height[8],raw_count;
int move_all(float push,uint16_t speed,uint8_t accel,float height,uint16_t lift_speed,uint8_t lift_accel,float yaw,float yaw_speed) {
 (void)accel;(void)lift_accel;(void)yaw_speed;
 assert(speed==grasp_value(GP_PUSH_SPEED));assert(lift_speed==grasp_value(GP_LIFT_SPEED));
 raw_push[raw_count]=push;raw_height[raw_count]=(int)height;raw_yaw[raw_count]=yaw;raw_count++;return 0;
}
#define YAW_HOME_ANGLE_DEG (grasp_value(GP_HOME)/10.0f+7.9f)
#define set_zhuashou_kai() grasp_open()
#define set_zhuashou_he() grasp_close()
__RAW_FUNCTIONS__
static void check_raw_defaults(void) {
 unsigned pos,i;
 const float pushes[3][5]={{-100,-48,-48,0,0},{63,20,-20,-48,-48},{63,-48,-48,0,0}};
 const int heights[3][5]={{50,10,33,0,0},{48,25,10,25,33},{48,10,33,0,0}};
 const float yaw[3]={182.8f,199.8f,165.8f};
 for(pos=1;pos<=3;pos++) {
  raw_count=0;yuantai_na((uint8_t)pos);assert(raw_count==(pos==2?5:3));
  for(i=0;i<(unsigned)raw_count;i++) {
   assert(raw_push[i]==pushes[pos-1][i]);assert(raw_height[i]==heights[pos-1][i]);
   assert(fabsf(raw_yaw[i]-(i==0 || (pos==2 && i==1)?yaw[pos-1]:62.8f))<0.001f);
  }
  raw_count=0;yuantai_na1((uint8_t)pos);assert(raw_count==1);
  assert(raw_push[0]==(pos==1?40:63));assert(raw_height[0]==(pos==1?0:18));
  assert(fabsf(raw_yaw[0]-yaw[pos-1])<0.001f);
 }
 /* Actual routines must pick up saved edits, rather than duplicate constants. */
 grasp.saved.value[GP_PUSH1]=-990;grasp.saved.value[GP_GRAB1]=51;
 grasp.saved.value[GP_RAW]=1759;grasp.saved.value[GP_LIFT_SPEED]=100;grasp.saved.value[GP_PUSH_SPEED]=80;
 raw_count=0;yuantai_na2(1);assert(raw_push[0]==-99 && raw_height[0]==51 && fabsf(raw_yaw[0]-183.8f)<0.001f);
 gp_defaults(&grasp.saved);
}
