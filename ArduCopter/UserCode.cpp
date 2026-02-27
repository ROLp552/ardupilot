#include "Copter.h"
#ifdef USERHOOK_INIT
void Copter::userhook_init()
{
    // put your initialisation code here
    // this will be called once at start-up
    low_pass_filter.set_cutoff_frequency(1.0f);
}
#endif

#ifdef USERHOOK_FASTLOOP
void Copter::userhook_FastLoop()
{
    // put your 100Hz code here
    copter.mode_rolquad.asignar_canalesradio();
    if(copter.mode_rolquad.get_state()==3){

        float fx=(refaux.x-copter.mode_rolquad.get_refx()); //Calculando la componente x(destino)
        float fy=refaux.y-copter.mode_rolquad.get_refy();//Calculando la componente y (destino)
        float F=sqrtf(powf(fx,2)+powf(fy,2)); //Calculando la magnitud del vector destino
       //ALTO:Revisar las referencias para otro tipo de trayectorias
        //esta condicion es indipensable para evitar la division por cero.

      if (!is_zero(fx)){
          //Se calula la nueva referencia en direccion al vector F con un angulo hacia el destino final
        float  refx=copter.mode_rolquad.get_refx()+sinf(asinf(fx/F))*0.4*(0.01);//ref.x=ref.x+sin(asin(fx/F))*(Velocidad en m/s deseado)*(Tiempo de muestreo);

        copter.mode_rolquad.set_referenciax(refx);


      }
      //esta condicion es indipensable para evitar la division por cero.
      if (!is_zero(fy)){
        float  refy=copter.mode_rolquad.get_refy()+cosf(acosf(fy/F))*0.4*(0.01);//ref.y=ref.y+(Velocidad en m/s deseado)*(Tiempo de muestreo);
        copter.mode_rolquad.set_referenciay(refy);

      }



    }

}
#endif

#ifdef USERHOOK_50HZLOOP
void Copter::userhook_50Hz()
{
    // put your 50Hz code here

    switch(copter.mode_rolquad.get_state()){
    case 1://Estabilizado
        copter.mode_rolquad.reset_controlx();
        copter.mode_rolquad.reset_controly();
        copter.mode_rolquad.reset_controlz();
        break;
    case 2: // auxiliar_despegue/aterrizaje
        copter.mode_rolquad.reset_controlz();
        copter.mode_rolquad.ejecutar_control_x();
        copter.mode_rolquad.ejecutar_control_y();
        break;
    case 3: //pos_hold
        copter.mode_rolquad.ejecutar_control_x();
        copter.mode_rolquad.ejecutar_control_y();
        copter.mode_rolquad.ejecutar_control_z();
        break;
    case 4: //Seguimiento de trayectorias
        copter.mode_rolquad.ejecutar_control_x();
        copter.mode_rolquad.ejecutar_control_y();
        copter.mode_rolquad.ejecutar_control_z();
        break;
    default:
        break;
    }
}
#endif

#ifdef USERHOOK_MEDIUMLOOP
void Copter::userhook_MediumLoop()
{
	//hal.console->printf("%d\t %d\t %d\t %d\t %d\t %d\t %d\n",copter.channel_roll->get_radio_in(),copter.channel_pitch->get_radio_in(),copter.channel_throttle->get_radio_in(),copter.channel_yaw->get_radio_in(),rc().get_radio_in(4),rc().get_radio_in(5),rc().get_radio_in(6));
    if(copter.channel_throttle->get_radio_in()>1150 && rc().get_radio_in(5)>1400 && rc().get_radio_in(5)<1600){
       if(flag_xy==false){
           copter.mode_rolquad.set_offsetx();
           copter.mode_rolquad.set_offsety();
           copter.mode_rolquad.set_offsetz();
           //tener cuidado, note que he puesto las referencias a cero; funciona si y solo si antes he sacado los offsets
           copter.mode_rolquad.set_referenciax(0.0f);
           copter.mode_rolquad.set_referenciay(0.0f);
           copter.mode_rolquad.set_referenciaz(0.0f);
           flag_xy=true;
         }
        flag_z=false;
        copter.mode_rolquad.set_state(2);
    }else if(copter.channel_throttle->get_radio_in()>1150 && rc().get_radio_in(5)>1900){
        if(flag_z==false){
            copter.mode_rolquad.set_referenciaz(copter.mode_rolquad.get_posz());
            flag_z=true;
        }
        copter.mode_rolquad.set_state(3);
    }else{
       flag_z=false; //atencion_ validar mejor porque esta entrando(cuando esta en 3 y regresas a 2)
       flag_xy=false;
       copter.mode_rolquad.set_state(1);
    }

    if(copter.mode_rolquad.get_state()==2 || copter.mode_rolquad.get_state()==3){
    float velocidad_deseadax=(copter.mode_rolquad.get_errorx()-copter.mode_rolquad.get_eantx())/0.1;
    copter.mode_rolquad.set_velocidaddeseada_x(low_pass_filter.apply(velocidad_deseadax, 0.1f)); //Calculamos la velocidad deseada
    float velocidad_deseaday=(copter.mode_rolquad.get_errory() -copter.mode_rolquad.get_eanty())/0.1;
    copter.mode_rolquad.set_velocidaddeseada_y(low_pass_filter.apply(velocidad_deseaday,0.1f)); //Calculamos la velocidad deseada
    copter.mode_rolquad.set_eantx(); //actualizamos el valor del error anterior
    copter.mode_rolquad.set_eanty();

    }

    if(copter.mode_rolquad.get_state()==3){
        copter.mode_rolquad.set_velocidaddeseada_z((copter.mode_rolquad.get_errorz() -copter.mode_rolquad.get_eantz())/0.1); //Calculamos la velocidad deseada
        copter.mode_rolquad.set_eantz(); //actualizamos el valor del error anterior

    }

}
#endif

#ifdef USERHOOK_SLOWLOOP
void Copter::userhook_SlowLoop()
{
    // put your 3.3Hz code here
}
#endif

#ifdef USERHOOK_SUPERSLOWLOOP
void Copter::userhook_SuperSlowLoop()
{
    // put your 1Hz code here
if(copter.mode_rolquad.get_state()==6 && T<=361){ //verificar que este en modo seguimiento de trayectorias
  // if(seg3>=1 && indice<=54){ //Limitando el valor del indice de acuerdo al tamaño del vector
    //refaux.x=float(float(refx_obs[indice])/10); //obteniendo los valores de referencia del vector
    //refaux.y=float(float(refy_obs[indice])/10);

    refaux.x=(-5*cosf(T*(3.1416/180))+5);
    refaux.y=(-5*sinf(T*(3.1416/180)));
    //indice=indice+1;
    //seg3=0;
    //}else{
      //  seg3=seg3+1;

    //hal.console->printf("%d\t %d\t %d\t %d\t %d\t %d\t %d\n",copter.channel_roll->get_radio_in(),copter.channel_pitch->get_radio_in(),copter.channel_throttle->get_radio_in(),copter.channel_yaw->get_radio_in(),rc().get_radio_in(4),rc().get_radio_in(5),rc().get_radio_in(6));

    T=T+4.6; // incremento del tiempo para circulo
}
}
//}
#endif

#ifdef USERHOOK_AUXSWITCH
void Copter::userhook_auxSwitch1(uint8_t ch_flag)
{
    // put your aux switch #1 handler here (CHx_OPT = 47)
}

void Copter::userhook_auxSwitch2(uint8_t ch_flag)
{
    // put your aux switch #2 handler here (CHx_OPT = 48)
}

void Copter::userhook_auxSwitch3(uint8_t ch_flag)
{
    // put your aux switch #3 handler here (CHx_OPT = 49)
}
#endif
