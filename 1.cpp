#include <iostream>
#include <iomanip>
#include <math.h>
using namespace std;
void funv();
void diedai();
double xvc[12]={103.9292369,103.9293539,103.9294872,30.7463571,30.7463708,30.7463819,0,1.0,0,0,0,0};   //经前纬后,速度仍按m算,计算时将经纬度转化成m 
double h[6]= {0, 0, 0, 0, 0, 0};
//输入的大矩阵，每三个元素分别代表三个无人机的位置经度、纬度、速度经度、纬度
    
double u_data[6];
double u_h[3];
double dt=0.2;     //采样周期 
double R=6367000;  //地球半径


void high()    //高度
{
	int i,j;
 double x3_data[3];      //位置高度分量
 double v3_data[3];      //速度高度分量
 double u3[3];           //加速度高度分量

 static const signed char L[9] = { 2, -1, -1 , -1, 2, -1, -1 , -1, 2 };

  for (j = 0; j < 3; j++) 
  {

	x3_data[j] = h[j];
	v3_data[j] = h[j+3];

  }

  for (i = 0; i < 3; i++) 
  {
    if (1 + i == 2) 
	{
     u3[i] = 0.0; 
    } 
	else                         //其他机设置控制律
	{
     double o;
     double k; 
     double r;
     double u;
     double c;
	 double x3_data[3];
	 double v3_data[3];
	 double u3[3];

	  o = 0.0;
	  k = 0.0;
	  r = 0.0;
	  c = 0.0;
	  u = 0.0;
  
	  u3[i] = 0.0; //u清零
      for (j = 0; j < 3; j++)
	  {
        if ((1 + i != 1 + j) && (L[i + 3 * j] == -1))                          //根据第i个无人机的邻居计算控制律
		{
          c= x3_data[i]-x3_data[j];                                             //如果传感器提供的高度是和长机的相对高度，那么应该和c相等
          k = pow(c,2);                                              //i与邻居j的间距的平方
		 // cout<<sqrt(k)<<endl;
          r = ((10.0 / k + k / 10.0) -25.6)*0.1;                                      //k取10时达到最小值
		 // cout<<r<<endl;
          u3[i] = u3[i] - 0.1 * c;
		 
        }
      }
       o = (o + v3_data[i]) - v3_data[1];
	  //计算i与邻居速度差并求和，僚机通信包含速度，但这里没有用到
      //cout<<q<<"  "<<p<<endl;
       u3[i] -= 1 * o;//加上速度对控制律的影响  
     
     if(u3[i]>1)
     {
      u3[i] = u3[i]/u3[i];
      }
    }    
  }
	for (j = 0; j < 3; j++) 
	{ 
      u_data[j+6] = u3[j];
      h[j]       += (h[3+j]*dt/2+u3[6+j]*pow(dt/2,2)/2);
      h[3+j]     += u3[j]*dt/2;

//cout<<fixed<<setprecision(7)<<u_data[j]<<"   "<<u_data[j+3]<<"    "<<u_data[j+6]<<"   "<<xvc[j]<<"   "<<xvc[3+j]<<"   "<<xvc[6+j]<<"   "<<xvc[9+j]<<"   "<<xvc[12+j]<<"   "<<xvc[15+j]<<"   "<<xvc[18+j]<<endl;
	}
} 

void funv()         //计算控制律
{

  int i;
  int j;
               
  double x1_data[3];      //位置经度分量
  double v1_data[3];      //速度经度分量
  double u1[3];           //加速度经度分量
  double x2_data[3];      //位置纬度分量
  double v2_data[3];      //速度纬度分量
  double u2[3];           //加速度纬度分量

  double q;
  double p;
  double o;
  double k; 
  double r;
  double u;
  double a,b,c;
  double s,Q,F,G;     //分别代表相位角(加相位角的部分后间距缩短速度明显减慢),相位角与目标相位之差产生的决定此部分加速度大小的参数,僚机相位角产生的加速度X轴分量,僚机相位角产生的加速度Y轴分量
   
  static const signed char L[9] = { 2, -1, -1 , -1, 2, -1, -1 , -1, 2 };//拓扑图，三架无人机，拉普拉斯矩阵为3x3矩阵（每三个元素换行），主对角线上元素代表邻居个数，第i行第j列元素为-1表示i与j为邻居。此例2为主机。
  //以上为定拓扑结构的无人机群组情况
                  //设置采样时间 


  for (j = 0; j < 3; j++) 
  {
    x1_data[j] = xvc[j];
    x2_data[j] = xvc[3 + j];   //经纬度
    v1_data[j] = xvc[6 + j];
    v2_data[j] = xvc[9 + j]; 



  }

  for (i = 0; i < 3; i++) 
  {
    if (1 + i == 2) 
	{
      u1[i] = 0.0;
      u2[i] = 0.0; //2号为主机，速度固定，加速度0
	//  u3[i] = 0.0; 
    } 
	else                         //其他机设置控制律
	{
      q = 0.0;
      p = 0.0;
	  o = 0.0;
	  k = 0.0;
	  r = 0.0;
      a = 0.0;
	  b = 0.0;
	  c = 0.0;
	  u = 0.0;
	  s = 0.0;
	  Q = 0.0;
	  F = 0.0;
	  G = 0.0;
      u1[i] = 0.0;
      u2[i] = 0.0; 
	 // u3[i] = 0.0; //u清零

          a=(x1_data[i] - x1_data[1])*3.1415926/180*cos((x2_data[i]+ x2_data[1])/2*3.1415926/180)*R;//经度（东西）方向距离差
	      b=(x2_data[i] - x2_data[1])*3.1415926/180*R;//纬度（南北）方向距离差
		//  c= x3_data[i]-x3_data[2];                                             
          k = pow(a,2)+pow(b,2);                                            //i与邻居j的间距的平方
		 // cout<<sqrt(k)<<endl;
          r = ((10.0 / k + k / 10.0) -25.6)*0.01;                                      //k取10时达到最小值
		 // cout<<r<<endl;
		  //相位角计算部分
		     s=atan2(b,a);                 //s为相位角 弧度

          if (i==0)                       //一号僚机将偏转到长机同纬度西侧
		  {
			  Q=fabs(3.1415926-fabs(s));  //Q相当于还需偏转的弧度值
			  if (b>0)					  //0在1北
			  {
				  G=-sin(s)*Q/3.1415926;  //水平方向上角度产生的加速度参数
                  F=cos(s)*Q/3.1415926;   //垂直方向
			  }
              else if (b<0)
              {
				   G=sin(s)*Q/3.1415926;
                   F=-cos(s)*Q/3.1415926;
              }
		  }
		  else if (i==2)                  //二号僚机将偏转到长机同纬度东侧
		  {
			  Q=fabs(s);
              if (b>0)
			  {
				  G=sin(s)*Q/3.1415926;  //水平方向
                  F=-cos(s)*Q/3.1415926; //垂直方向
			  }
               else if (b<0)
			   {
                  G=-sin(s)*Q/3.1415926;
                  F=cos(s)*Q/3.1415926;
			   }
          }
		  
      cout<<G<<" "<<F<<" "<<s<<" "<<Q<<" "<<a<<" "<<b<<endl;

      q = (q + v1_data[i]) - v1_data[1];
      p = (p + v2_data[i]) - v2_data[1]; 
	 // o = (o + v3_data[i]) - v3_data[1];
	  //计算i与邻居速度差并求和，僚机通信包含速度，但这里没有用到
      //cout<<q<<"  "<<p<<endl;
	  u1[i] =u1[i] - r * a / sqrt(k) - 1 * q+10*G;  // u1 是经度 ，即东向
      u2[i] =u2[i] - r * b / sqrt(k) - 1 * p+10*F; 
	  //	  u3[i] = u3[i] - 0.1 * c;
	//  u3[i] -= 1 * o;//加上速度对控制律的影响  
      u=sqrt(pow(u1[i],2)+pow(u2[i],2));
     if(u>1)
     {
        u1[i] = u1[i]/u;
		 u2[i] = u2[i]/u;
	//	 u3[i] = u3[i]/u;
      }
    }    
  }
	for (j = 0; j < 3; j++) 
	{ 
      u_data[j]   = u1[j]; 
      u_data[j+3] = u2[j];  
	//  u_data[j+6] = u3[j];
      xvc[j]     += (xvc[6+j]*dt/2+u1[j]*pow(dt/2,2)/2)*180/(cos(xvc[3+j]*3.1415926/180)*3.1415926*R);                                             
      xvc[3+j]   += (xvc[9+j]*dt/2+u2[3+j]*pow(dt/2,2)/2)*180/(3.1415926*R);
//	  h[j]       += (h[3+j]*dt/2+u3[6+j]*pow(dt/2,2)/2);
      xvc[6+j]   += u1[j]*dt/2;
      xvc[9+j]   += u2[j]*dt/2;
 //     h[3+j]     += u3[j]*dt/2;
//cout<<fixed<<setprecision(7)<<u_data[j]<<"   "<<u_data[j+3]<<"    "<<u_data[j+6]<<"   "<<xvc[j]<<"   "<<xvc[3+j]<<"   "<<xvc[6+j]<<"   "<<xvc[9+j]<<"   "<<xvc[12+j]<<"   "<<xvc[15+j]<<"   "<<xvc[18+j]<<endl;
	}
}

void diedai()      //迭代函数（四阶龙格库塔）
{

	double dv1[6];
    double dv2[6];
    double dv3[6];
    double u_ture[6];
    double xvc_tem[12];
//	double h_term[6];
    int j;

  for (j=0;j<12;j++)
		{
			xvc_tem[j]=xvc[j];
        }

  for (j=0;j<6;j++)
		{
	//		h_term[j]=h[j];
        }

        funv();  
	//	high();

		for (j=0;j<3;j++)
        {
          dv1[j]   = u_data[j];
		  dv1[j+3] = u_data[j+3];
	//	  dv1[j+6] = u_data[j+6];
		}
	   
        funv();
	//	high();

		for (j=0;j<3;j++)
        {
          dv2[j]   = u_data[j];
		  dv2[j+3] = u_data[j+3];
		//  dv2[j+6] = u_data[j+6];
		}
	   
	    funv();
	//	high();

		for (j=0;j<3;j++)
        {
          dv3[j]   = u_data[j];
		  dv3[j+3] = u_data[j+3];
	//	  dv3[j+6] = u_data[j+3];
		}
	   
       for (j=0;j<3;j++)
        {
          u_ture[j]   = (dv1[j]+4*dv2[j]+dv3[j])/6;
          u_ture[j+3] = (dv1[j+3]+4*dv2[j+3]+dv3[j+3])/6;
		//  u_ture[j+6] = (dv1[j+6]+4*dv2[j+6]+dv3[j+6])/6;
		}

	   for (j=0;j<12;j++)
		{
			xvc[j]=xvc_tem[j];
        }

	    for (j=0;j<6;j++)
		{
     //		h[j]=h_term[j];
        }

	  for (j = 0; j < 3; j++) 
	{   
      xvc[j]     += (xvc[6+j]*dt+u_ture[j]*pow(dt,2)/2)*180/(R*cos(xvc[3+j]*3.1415926/180)*3.1415926);                                             
	  xvc[3+j]   += (xvc[9+j]*dt+u_ture[3+j]*pow(dt,2)/2)*180/(3.1415926*R);
	//  h[j]       += (h[3+j]*dt+u_ture[6+j]*pow(dt,2)/2);
      xvc[6+j]   += u_ture[j]*dt;
      xvc[9+j]   += u_ture[j+3]*dt;
     // h[3+j]     += u_ture[j+6]*dt;
      
	  double v;
	  v=sqrt(pow(xvc[6+j],2)+pow(xvc[9+j],2));
 	  if(v>3)
      {
         xvc[6+j] =xvc[6+j]*3/v;
		 xvc[9+j] =xvc[9+j]*3/v;
	//	 xvc[15+j] =xvc[15+j]*3/v;
      }

  cout<<fixed<<setprecision(7)<<"经纬:"<<u_ture[j]<<"   "<<u_ture[j+3]<<"   "<<xvc[j]<<"   "<<xvc[3+j]<<"   "<<xvc[6+j]<<"   "<<xvc[9+j]<<endl;

  //经度加速度  纬度加速度  经度  纬度  经度速度  纬度速度 
	  // cout<<fixed<<setprecision(7)<<xvc[j]<<"   "<<xvc[3+j]<<endl;
  //cout<<fixed<<setprecision(7)<<"高:"<<u_ture[j+6]<<"  "<<h[j]<<"  "<<h[j+3]<<endl;
	}
	cout<<endl;
}




	

int main(void)
{
	int t;
    double n=50/dt;                  //迭代次数=飞行时间60s/采样周期  
	for ( t=0; t<n;t++)
	{
       diedai(); 
	   
	}
	return 0;
}
