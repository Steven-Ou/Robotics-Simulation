\p 5000

kinematics:([] 
  time:`timespan$(); 
  simTime:`float$();
  shoulderElv:`float$(); 
  elbowFlex:`float$(); 
  handX:`float$(); 
  handY:`float$(); 
  handZ:`float$()
 )

upd:{[t; x] t insert x}

0N!"kdb+ RDB listening on port 5000...";