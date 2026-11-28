MODULE LabEgm
  ! EGM articular a 4 ms (modo seguimiento). Se instala por RWS junto a LabJointRws.
  ! SIN PROBAR en el IRC5 real: sintaxis revisada linea a linea contra EGM_ROS.mod
  ! (respaldo 17/11, mismo patron EGMGetId / EGMSetupUC / EGMActJoint / EGMRunJoint)
  ! e IRB120_EGM_Prueba.mod. Opcion 689-1 y dispositivo UDPUC pendientes (SIOC_egm.cfg).
  ! DUDAS (comprobar con Comprobar programa en el FlexPendant): \SampleRate:=4 y
  ! RampInTime:=0.05 (limite inferior), \CommTimeout en EGMSetupUC, RETURN en ERROR.
  ! La PC escribe pcEgmPedir (TRUE = quiero EGM). El robot publica rbEgmEstado:
  ! 0 espera, 1 activo, 2 error de comunicacion, 3 otro error; rbEgmCiclos cuenta
  ! los retornos de EGMRunJoint. Maximo 4900 caracteres (RWS corta a 5000).
  PERS bool pcEgmPedir := FALSE;
  PERS num rbEgmEstado := 0;
  PERS num rbEgmCiclos := 0;
  PERS string pcEgmDispositivo := "ROB_1";
  LOCAL VAR egmident egmId;
  LOCAL VAR bool egmUsado := FALSE;
  LOCAL CONST egm_minmax convergencia := [-0.1, 0.1];
  ! Desviaciones maximas respecto de lo programado: prudentes, subir solo tras probar.
  LOCAL CONST num maxPosGrados := 20;
  LOCAL CONST num maxVelGradosS := 20;

  PROC ServidorEgm()
    rbEgmEstado := 0;
    TPWrite "LabEgm: esperando pcEgmPedir.";
    WHILE TRUE DO
      WaitUntil pcEgmPedir;
      SesionEgm;
      ! Los estados de error (2, 3) se conservan hasta la proxima peticion para que la PC los lea.
      IF rbEgmEstado = 1 THEN
        rbEgmEstado := 0;
      ENDIF
    ENDWHILE
  ENDPROC

  LOCAL PROC SesionEgm()
    IF egmUsado THEN
      EGMReset egmId;
      egmUsado := FALSE;
    ENDIF
    EGMGetId egmId;
    egmUsado := TRUE;
    ! \CommTimeout copiado de IRB120_EGM_Prueba.mod: sin probar en el robot.
    EGMSetupUC ROB_1, egmId, "default", pcEgmDispositivo \Joint \CommTimeout:=0.5;
    EGMActJoint egmId
      \J1:=convergencia \J2:=convergencia \J3:=convergencia
      \J4:=convergencia \J5:=convergencia \J6:=convergencia
      \SampleRate:=4 \MaxPosDeviation:=maxPosGrados \MaxSpeedDeviation:=maxVelGradosS;
    rbEgmEstado := 1;
    TPWrite "LabEgm: EGM activo.";
    WHILE pcEgmPedir DO
      ! Vuelve cuando el robot converge CondTime s; se re-entra mientras se pida.
      ! Si la PC mueve sin parar no converge y no se re-evalua pcEgmPedir: para salir, la PC
      ! escribe pcEgmPedir := FALSE y detiene RAPID (panel: egm_detener).
      EGMRunJoint egmId, EGM_STOP_HOLD, \J1 \J2 \J3 \J4 \J5 \J6
        \CondTime:=1 \RampInTime:=0.05 \RampOutTime:=0.5;
      rbEgmCiclos := rbEgmCiclos + 1;
    ENDWHILE
    EGMReset egmId;
    egmUsado := FALSE;
    TPWrite "LabEgm: EGM terminado.";
  ERROR
    ! Si la PC deja de enviar llega ERR_UDPUC_COMM: se corta, se pide de nuevo a la PC
    ! (pcEgmPedir FALSE) y se vuelve a esperar. RETURN en el manejador: sin probar.
    IF ERRNO = ERR_UDPUC_COMM THEN
      rbEgmEstado := 2;
      TPWrite "LabEgm: sin datos de la PC.";
    ELSE
      rbEgmEstado := 3;
      TPWrite "LabEgm: error EGM"\Num:=ERRNO;
    ENDIF
    IF egmUsado THEN
      EGMReset egmId;
      egmUsado := FALSE;
    ENDIF
    pcEgmPedir := FALSE;
    RETURN;
  ENDPROC
ENDMODULE
