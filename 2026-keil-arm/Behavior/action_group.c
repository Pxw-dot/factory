#include "ArmTask.h"
#include "action_group.h"
#include "user_lib.h"

extern Motor_Parameters Robot_Arm_Datas;

uint8_t action_flag=0;

extern uint8_t arm_mg_flag;

extern float A,A0,y1k,temp_pitch1,temp_angle[6];

extern referee_mappingdata_t referee_mapping_data;

float action_angle[6][6]={16.377f,-86.734f,-40.683f,-32.972f,21.347f,-13.655f,
                          16.333f,-78.872f,-43.073f,-23.263f,41.631f,-13.655f,
                          -7.157f,-94.012f,-25.475f,-15.187f,25.781f,-13.655f,
                         -22.482f,-80.035f,-37.650f,-122.792f,11.602f,-8.869f,
                         -22.350f,-78.591f,-40.943f,-119.252f,50.503f,-8.869f,
                         -23.009f,-72.153f,-41.834f,-124.596f,37.244f,-8.869f};
float Action[6]={0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};


void Aim_calc()
{
     Robot_Arm_Datas.Arm_Location_Aim.Struct.Yaw       = (1.0f-A)*Action[0]+A*temp_angle[0];
//    y1k  = (1.0f-A0)*RxBufferData[2].Pitch1+A0*temp_angle[1];
//    Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1    = (1.0f-A0)*y1k+A0*temp_pitch1;
       y1k  = (1.0f-A0)*Action[1]+A0*temp_angle[1];
       Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1    = (1.0f-A0)*y1k+A0*temp_pitch1;
    Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch2    = (1.0f-A)*Action[2]+A*temp_angle[2];
    Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1     = (1.0f-A)*Action[3]+A*temp_angle[3];
    Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3    = (1.0f-A)*Action[4]+A*temp_angle[4];
    Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll2     = (1.0f-A)*Action[5]+A*temp_angle[5];
    
    temp_angle[0]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Yaw;
//    temp_angle[1]=y1k;
//    temp_pitch1=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1;
       temp_angle[1]=y1k;
       temp_pitch1=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1;
    temp_angle[2]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch2;
    temp_angle[3]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1;
    temp_angle[4]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3;
    temp_angle[5]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll2;
}

void action_fun()
{
    
    if(Robot_Arm_Datas.RC_Data->rc.ch[3]>=200)
    {
        
    }
    else if(Robot_Arm_Datas.RC_Data->rc.ch[3]<=-200)
    {
        switch(action_flag)
			{
            case 0:
                Action[0]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Yaw;
                Action[1]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1;
                Action[2]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch2;
                Action[3]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1;
                Action[4]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3;
                Action[5]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll2;
            
                temp_angle[0]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Yaw;
                temp_angle[1]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1;
                temp_angle[2]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch2;
                temp_angle[3]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1;
                temp_angle[4]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3;
                temp_angle[5]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll2;
                temp_pitch1=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1;
                osDelay(300);
                action_flag++;
            break;
            
            
				case 1:
                if(Action[3]>0.0f)
			    {Action[3]-=0.03f;
                 Action[3]=Action[3]<0.0f?0.0f:Action[3];}
                else
                {Action[3]+=0.03f;
                Action[3]=Action[3]>0.0f?0.0f:Action[3];}
                if(Action[4]>0.0f)
			    {Action[4]-=0.03f;
                 Action[4]=Action[4]<0.0f?0.0f:Action[4];}
                else
                {Action[4]+=0.03f;
                Action[4]=Action[4]>0.0f?0.0f:Action[4];}
                if(Action[5]>0.0f)
			    {Action[5]-=0.03f;
                 Action[5]=Action[5]<0.0f?0.0f:Action[5];}
                else
                {Action[5]+=0.03f;
                Action[5]=Action[5]>0.0f?0.0f:Action[5];}
       if(my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1)<=0.001f
       &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3)<=0.001f
       &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll2)<=0.001f)
                {action_flag++;
                osDelay(300);}
				break;
                
                
				case 2:
              if(Action[0]<action_angle[0][0])
              {Action[0]+=0.03f;
               Action[0]=Action[0]>action_angle[0][0]?action_angle[0][0]:Action[0];}
              else
              {Action[0]-=0.03f;
              Action[0]=Action[0]<action_angle[0][0]?action_angle[0][0]:Action[0];}
              
              
                if(Action[1]<action_angle[0][1])
              {Action[1]+=0.03f;
               Action[1]=Action[1]>action_angle[0][1]?action_angle[0][1]:Action[1];}
              else
              {Action[1]-=0.03f;
              Action[1]=Action[1]<action_angle[0][1]?action_angle[0][1]:Action[1];}
              
              
                if(Action[2]<action_angle[0][2])
              {Action[2]+=0.03f;
               Action[2]=Action[2]>action_angle[0][2]?action_angle[0][2]:Action[2];}
              else
              {Action[2]-=0.03f;
              Action[2]=Action[2]<action_angle[0][2]?action_angle[0][2]:Action[2];}
              
              
              if(my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Yaw-action_angle[0][0])<=0.001f
               &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1-action_angle[0][1])<=0.001f
               &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch2-action_angle[0][2])<=0.001f)
              {action_flag++;
                osDelay(300);}
				break;
                
                
				case 3:
                if(Action[3]<action_angle[0][3])
              {Action[3]+=0.03f ;
               Action[3]=Action[3]>action_angle[0][3]?action_angle[0][3]:Action[3];}
              else
              {Action[3]-=0.03f;
              Action[3]=Action[3]<action_angle[0][3]?action_angle[0][3]:Action[3];}
              
              
                if(Action[4]<action_angle[0][4])
              {Action[4]+=0.03f;
               Action[4]=Action[4]>action_angle[0][4]?action_angle[0][4]:Action[4];}
              else
              {Action[4]-=0.03f;
              Action[4]=Action[4]<action_angle[0][4]?action_angle[0][4]:Action[4];}
              
              
                if(Action[5]<action_angle[0][5])
              {Action[5]+=0.03f;
               Action[5]=Action[5]>action_angle[0][5]?action_angle[0][5]:Action[5];}
              else
              {Action[5]-=0.03f;
              Action[5]=Action[5]<action_angle[0][5]?action_angle[0][5]:Action[5];}    
                
                
		      if(my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1-action_angle[0][3])<=0.001f
               &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3-action_angle[0][4])<=0.001f
               &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll2-action_angle[0][5])<=0.001f)
              {action_flag++;
                osDelay(300);}
				break;
                
                
                case 4:
               if(Action[0]<action_angle[1][0])
              {Action[0]+=0.03f;
               Action[0]=Action[0]>action_angle[1][0]?action_angle[1][0]:Action[0];}
              else
              {Action[0]-=0.03f;
              Action[0]=Action[0]<action_angle[1][0]?action_angle[1][0]:Action[0];}
              
              if(Action[3]<action_angle[1][3])
              {Action[3]+=0.03f;
               Action[3]=Action[3]>action_angle[1][3]?action_angle[1][3]:Action[3];}
              else
              {Action[3]-=0.03f;
              Action[3]=Action[3]<action_angle[1][3]?action_angle[1][3]:Action[3];}
              
              if(my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1-action_angle[1][3])<=0.001f
               &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Yaw-action_angle[1][0])<=0.001f)
              {action_flag++;
                osDelay(300);}
                break;
                
                
                case 5:
               if(Action[1]<action_angle[1][1])
              {Action[1]+=0.03f;
               Action[1]=Action[1]>action_angle[1][1]?action_angle[1][1]:Action[1];}
              else
              {Action[1]-=0.03f;
              Action[1]=Action[1]<action_angle[1][1]?action_angle[1][1]:Action[1];}
              
              
                if(Action[2]<action_angle[1][2])
              {Action[2]+=0.03f;
               Action[2]=Action[2]>action_angle[1][2]?action_angle[1][2]:Action[2];}
              else
              {Action[2]-=0.03f;
              Action[2]=Action[2]<action_angle[1][2]?action_angle[1][2]:Action[2];}
              
              if(Action[4]<action_angle[1][4])
              {Action[4]+=0.03f;
               Action[4]=Action[4]>action_angle[1][4]?action_angle[1][4]:Action[4];}
              else
              {Action[4]-=0.03f;
              Action[4]=Action[4]<action_angle[1][4]?action_angle[1][4]:Action[4];}
              
              if(my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1-action_angle[1][1])<=0.001f
               &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch2-action_angle[1][2])<=0.001f
               &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3-action_angle[1][4])<=0.001f)
              {action_flag++;
                  referee_mapping_data.ext_customcontroler_data.Key_State=1.0f;
                osDelay(300);}
                break;
                
                
                case 6:
               if(Action[0]<action_angle[2][0])
              {Action[0]+=0.03f;
               Action[0]=Action[0]>action_angle[2][0]?action_angle[2][0]:Action[0];}
              else
              {Action[0]-=0.03f;
              Action[0]=Action[0]<action_angle[2][0]?action_angle[2][0]:Action[0];}
              
              
                if(Action[1]<action_angle[2][1])
              {Action[1]+=0.03f;
               Action[1]=Action[1]>action_angle[2][1]?action_angle[2][1]:Action[1];}
              else
              {Action[1]-=0.03f;
              Action[1]=Action[1]<action_angle[2][1]?action_angle[2][1]:Action[1];}
              
              
                if(Action[2]<action_angle[2][2])
              {Action[2]+=0.03f;
               Action[2]=Action[2]>action_angle[2][2]?action_angle[2][2]:Action[2];}
              else
              {Action[2]-=0.03f;
              Action[2]=Action[2]<action_angle[2][2]?action_angle[2][2]:Action[2];}
              
              
              if(Action[3]<action_angle[2][3])
              {Action[3]+=0.03f;
               Action[3]=Action[3]>action_angle[2][3]?action_angle[2][3]:Action[3];}
              else
              {Action[3]-=0.03f;
              Action[3]=Action[3]<action_angle[2][3]?action_angle[2][3]:Action[3];}
              
              
                if(Action[4]<action_angle[2][4])
              {Action[4]+=0.03f;
               Action[4]=Action[4]>action_angle[2][4]?action_angle[2][4]:Action[4];}
              else
              {Action[4]-=0.03f;
              Action[4]=Action[4]<action_angle[2][4]?action_angle[2][4]:Action[4];}
              if(my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Yaw-action_angle[2][0])<=0.001f
               &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1-action_angle[2][1])<=0.001f
               &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch2-action_angle[2][2])<=0.001f
               &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1-action_angle[2][3])<=0.001f
               &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3-action_angle[2][4])<=0.001f)
              {action_flag++;
                  referee_mapping_data.ext_customcontroler_data.Key_State=1.0f;
                osDelay(300);}
                break;

                case 7:
                    if(Action[3]>0.0f)
			    {Action[3]-=0.03f;
                 Action[3]=Action[3]<0.0f?0.0f:Action[3];}
                else
                {Action[3]+=0.03f;
                Action[3]=Action[3]>0.0f?0.0f:Action[3];}
                if(Action[4]>0.0f)
			    {Action[4]-=0.03f;
                 Action[4]=Action[4]<0.0f?0.0f:Action[4];}
                else
                {Action[4]+=0.03f;
                Action[4]=Action[4]>0.0f?0.0f:Action[4];}
                if(Action[5]>0.0f)
			    {Action[5]-=0.03f;
                 Action[5]=Action[5]<0.0f?0.0f:Action[5];}
                else
                {Action[5]+=0.03f;
                Action[5]=Action[5]>0.0f?0.0f:Action[5];}
       if(my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1)<=0.001f
       &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3)<=0.001f
       &&my_fabs(Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll2)<=0.001f)
                {action_flag++;
                 referee_mapping_data.ext_customcontroler_data.Key_State=2.0f;
                osDelay(300);}
                break;
                
                 case 8:
                break;
				
			}
            Aim_calc();
    }
    else if(Robot_Arm_Datas.RC_Data->rc.ch[1]>=200)
    {
        
    }
    else if(Robot_Arm_Datas.RC_Data->rc.ch[1]<=-200)
    {
        
    }
     
}




