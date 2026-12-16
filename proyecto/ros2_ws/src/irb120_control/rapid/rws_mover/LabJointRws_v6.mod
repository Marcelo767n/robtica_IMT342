MODULE LabJointRws
 ! V6 servidor PC (16/12/2026): v4 + ruta sin paradas. Docs: rws_mover.py.
 ! pcN=0: una orden a pcTarget (como v4). pcN>0: pcRuta{1..pcN} seguida,
 ! cada punto con pcVel (% vMax) y pcZona (mm, 0 = parar). Valida TODO antes.
 ! rbCodigo 1 moviendo 2 llegada -1 vacio -2 limites -3 paso -4 modo -6 pcN.
 CONST num maxPasoDeg := 45;
 CONST num margenDeg := 2;
 ! TRUE solo con autorizacion (modo AUTO).
 CONST bool permitirAuto := FALSE;
 ! [TCP mm/s, orientacion grados/s, ejes externos]
 CONST speeddata vMax := [250,60,250,60];
 PERS num pcVelPct := 20;
 PERS jointtarget pcTarget := [[9E9,9E9,9E9,9E9,9E9,9E9],[9E9,9E9,9E9,9E9,9E9,9E9]];
 PERS num pcN := 0;
 PERS robjoint pcRuta{12} := [[0,0,0,0,0,0],[0,0,0,0,0,0],[0,0,0,0,0,0],[0,0,0,0,0,0],[0,0,0,0,0,0],[0,0,0,0,0,0],[0,0,0,0,0,0],[0,0,0,0,0,0],[0,0,0,0,0,0],[0,0,0,0,0,0],[0,0,0,0,0,0],[0,0,0,0,0,0]];
 PERS num pcVel{12} := [0,0,0,0,0,0,0,0,0,0,0,0];
 PERS num pcZona{12} := [0,0,0,0,0,0,0,0,0,0,0,0];
 PERS num pcSeq := 0;
 PERS num pcFin := 0;
 PERS num rbSeq := 0;
 PERS num rbCodigo := 0;
 PERS num rbActivo := 0;

 PROC ServidorPC()
  VAR jointtarget objetivo;
  VAR jointtarget actual;
  VAR num seq := 0;
  VAR num respuesta := 0;
  VAR errnum motivo := 0;
  VAR speeddata vOrden;
  VAR num pct := 20;

  rbActivo := 0;
  IF ModoPermitido() = FALSE THEN
   TPWrite "Seleccione manual reducido.";
   RETURN;
  ENDIF
  TPReadFK respuesta,"Aceptar objetivos enviados por la PC?",stEmpty,stEmpty,stEmpty,"Iniciar","Cancelar"\MaxTime:=120\BreakFlag:=motivo;
  IF motivo <> 0 OR respuesta <> 4 THEN
   TPWrite "Servidor PC cancelado.";
   RETURN;
  ENDIF
  ! Ignorar cualquier orden escrita antes del arranque.
  pcFin := 0;
  rbCodigo := 0;
  rbSeq := pcSeq;
  rbActivo := 1;
  AccSet 50, 50;
  TPWrite "Servidor PC activo. Esperando objetivos.";
  WHILE pcFin = 0 DO
   IF pcSeq <> rbSeq THEN
    seq := pcSeq;
    IF pcN > 0 THEN
     Ruta pcN;
    ELSE
    objetivo := pcTarget;
    actual := CJointT();
    rbCodigo := Validar(objetivo.robax, actual.robax);
    IF rbCodigo = 0 THEN
     rbCodigo := 1;
     TPWrite "Moviendo orden"\Num:=seq;
     objetivo.extax := actual.extax;
     pct := pcVelPct;
     IF pct < 1 OR pct > 100 THEN
      pct := 20;
     ENDIF
     vOrden := vMax;
     vOrden.v_tcp := vMax.v_tcp * pct / 100;
     vOrden.v_ori := vMax.v_ori * pct / 100;
     MoveAbsJ objetivo,vOrden,fine,tool0;
     rbCodigo := 2;
    ELSE
     TPWrite "Orden rechazada, codigo"\Num:=rbCodigo;
    ENDIF
    ENDIF
    rbSeq := seq;
   ENDIF
   WaitTime 0.1;
  ENDWHILE
  rbActivo := 0;
  AccSet 100, 100;
  TPWrite "Servidor PC terminado.";
 ENDPROC

 LOCAL PROC Ruta(num n)
  VAR jointtarget antes;
  VAR jointtarget p;
  VAR speeddata v;
  VAR zonedata z := z10;

  IF n > 12 OR n <> Trunc(n) THEN
   rbCodigo := -6;
   RETURN;
  ENDIF
  antes := CJointT();
  p := antes;
  FOR i FROM 1 TO n DO
   p.robax := pcRuta{i};
   rbCodigo := Validar(p.robax, antes.robax);
   IF rbCodigo <> 0 OR pcVel{i} < 1 OR pcVel{i} > 100 THEN
    IF rbCodigo = 0 THEN
     rbCodigo := -6;
    ENDIF
    RETURN;
   ENDIF
   antes := p;
  ENDFOR
  rbCodigo := 1;
  FOR i FROM 1 TO n DO
   p.robax := pcRuta{i};
   v := vMax;
   v.v_tcp := vMax.v_tcp * pcVel{i} / 100;
   v.v_ori := vMax.v_ori * pcVel{i} / 100;
   IF i = n OR pcZona{i} < 1 THEN
    MoveAbsJ p,v,fine,tool0;
   ELSE
    z.pzone_tcp := pcZona{i};
    z.pzone_ori := 1.5 * pcZona{i};
    MoveAbsJ p,v,z,tool0;
   ENDIF
  ENDFOR
  rbCodigo := 2;
 ENDPROC

 LOCAL FUNC bool ModoPermitido()
  VAR bool permitido := FALSE;
  IF OpMode() = OP_MAN_PROG THEN
   permitido := TRUE;
  ELSEIF permitirAuto THEN
   IF OpMode() = OP_AUTO THEN
    permitido := TRUE;
   ENDIF
  ENDIF
  RETURN permitido;
 ENDFUNC

 LOCAL FUNC num Validar(robjoint q, robjoint actual)
  IF ModoPermitido() = FALSE THEN
   RETURN -4;
  ENDIF
  IF Abs(q.rax_1) > 1000 OR Abs(q.rax_2) > 1000 OR Abs(q.rax_3) > 1000 OR
  Abs(q.rax_4) > 1000 OR Abs(q.rax_5) > 1000 OR Abs(q.rax_6) > 1000 THEN
   RETURN -1;
  ENDIF
  IF q.rax_1 < (-165 + margenDeg) OR q.rax_1 > (165 - margenDeg) OR
  q.rax_2 < (-110 + margenDeg) OR q.rax_2 > (110 - margenDeg) OR
  q.rax_3 < (-110 + margenDeg) OR q.rax_3 > (70 - margenDeg) OR
  q.rax_4 < (-160 + margenDeg) OR q.rax_4 > (160 - margenDeg) OR
  q.rax_5 < (-120 + margenDeg) OR q.rax_5 > (120 - margenDeg) OR
  q.rax_6 < (-400 + margenDeg) OR q.rax_6 > (400 - margenDeg) THEN
   RETURN -2;
  ENDIF
  IF Abs(q.rax_1 - actual.rax_1) > maxPasoDeg OR Abs(q.rax_2 - actual.rax_2) > maxPasoDeg OR
  Abs(q.rax_3 - actual.rax_3) > maxPasoDeg OR Abs(q.rax_4 - actual.rax_4) > maxPasoDeg OR
  Abs(q.rax_5 - actual.rax_5) > maxPasoDeg OR Abs(q.rax_6 - actual.rax_6) > maxPasoDeg THEN
   RETURN -3;
  ENDIF
  RETURN 0;
 ENDFUNC
ENDMODULE
