%  sig.buff3=[sig.buff3;Td sig.er sig.ukp];
                            

vTd1=sigxDOF.buff3(:,1);
er=sigxDOF.buff3(:,2);
ukp=sigxDOF.buff3(:,3);
ef=sigxDOF.buff3(:,4);
ukpSAT=sigxDOF.buff3(:,5);

figure(6)
subplot(2,1,1)
plot(vTd1,er,'b','LineWidth',2)
hold on
%plot(vTd1,ef,'r','LineWidth',2)
%hold off
subplot(2,1,2)
hold on
plot(vTd1,ukpSAT,'b','LineWidth',2)
%hold off


vTd1=sigyDOF.buff3(:,1);
er=sigyDOF.buff3(:,2);
ukp=sigyDOF.buff3(:,3);
ef=sigyDOF.buff3(:,4);
ukpSAT=sigyDOF.buff3(:,5);

subplot(2,1,1)
plot(vTd1,er,'r','LineWidth',2)
%hold on
%plot(vTd1,ef,'r','LineWidth',2)
%hold off
subplot(2,1,2)
%hold on
plot(vTd1,ukpSAT,'r','LineWidth',2)
%hold off

vTd1=sigzDOF.buff3(:,1);
er=sigzDOF.buff3(:,2);
ukp=sigzDOF.buff3(:,3);
ef=sigzDOF.buff3(:,4);
ukpSAT=sigzDOF.buff3(:,5);

subplot(2,1,1)
plot(vTd1,er,'g','LineWidth',2)
%hold on
%plot(vTd1,ef,'r','LineWidth',2)
%hold off
subplot(2,1,2)
%hold on
plot(vTd1,ukpSAT,'g','LineWidth',2)
%hold off

vTd1=sigyawDOF.buff3(:,1);
er=sigyawDOF.buff3(:,2);
ukp=sigyawDOF.buff3(:,3);
ef=sigyawDOF.buff3(:,4);
ukpSAT=sigyawDOF.buff3(:,5);

subplot(2,1,1)
plot(vTd1,er,'m','LineWidth',2)
%hold on
%plot(vTd1,ef,'r','LineWidth',2)
%hold off
subplot(2,1,2)
%hold on
plot(vTd1,ukpSAT,'m','LineWidth',2)
%hold off
