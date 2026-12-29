function sixaxis(th1,th2,th3,th4,th5,th6)
%% A function named 'sixaxis' used to generate the DH model of the 3D model of a 6-axis robot %%
% INPUT(S):  th1, th2, th3, th4, th5, th6: The six revolute angles     
% OUTPUT(S): NIL- But outputs can be added if required by user
% Copyrights: Swaminath Venkateswaran, Assistant Professor/Researcher: ESILV/DVRC
%%
    % Initialization of coordinates %%
    O= [0;0;0];
    A = O+ [0;0;45];
    E = O+ [0;0;25];
    F = O+ [0;0;15];
    G = O+ [0;0;20];

%% Link-1 (blue) and first revolute joint (blue) %%
    
    % Construction of link from origin to base of first revolute joint %
    figure(2)
    plot3([O(1),A(1)],[O(2),A(2)],[O(3),A(3)],'color','b','LineWidth',2)
    hold on;
    scatter3(0,0,0,'MarkerEdgeColor','k','MarkerFaceColor','k','Linewidth',1)
    scatter3(A(1),A(2),A(3),'MarkerEdgeColor','k','MarkerFaceColor','b','Linewidth',1)
    
    % Plot parameters %
    
    xlim([-200,200]);
    ylim([-200,200]);
    zlim([0,200]);
    xlabel('x')
    ylabel('y')
    zlabel('z')
    grid on;
    grid minor;
    set(gcf,'color','white')
    set(gca,'FontSize',20,'FontName','Times New Roman','FontWeight','Bold');
    x0 = 25; y0 = 45; % Origin for the plot screen
    largeur =950; % Length of plot screen from origin
    hauteur =550; % Width of plot screen from origin
    set(gcf,'units','points','position',[ x0, y0, largeur, hauteur])
    
    % Generation of first revolute joint & links - Blue colored%
    theta= 0:0.1:2*pi;
    r= 2;
    x1= r.*cos(theta);y1= r.*sin(theta);
    z1= zeros(1, length(x1));
    z1= z1+10;
    z2= z1+15;
    fill3(x1,y1,z1,'b');
    fill3(x1,y1,z2,'b');
    for j= 1:length(x1)
        plot3([x1(1,j),x1(1,j)],[y1(1,j),y1(1,j)],[z1(1,j),z2(1,j)],'b','LineWidth',2);
    end
    
    % Generation of second revolute joint & links- Red colored %

    [rx1,~,~]= rotations(pi/2);
    [~,~,rz1]= rotations(th1);

    Aux1= [0;0;-7.5];
    Aux2= [0;0;7.5];
    Aux1= rz1*rx1*Aux1;
    Aux2= rz1*rx1*Aux2;

    B= A+Aux1;
    C= A+Aux2;

    cylinderplot (theta,B,C,r,rz1*rx1,'r'); % Calling sub-function cylinderplot to create cylinder %

    
    % Generation of third revolute joint & links- Magenta colored %

    [~,ry1,~]= rotations(pi/2);
    [~,~,rz2]= rotations(th2);
    D= rz1*rx1*rz2*ry1*O;
    E= rz1*rx1*rz2*ry1*E;
    D= A+D;
    E= A+E;
    plot3([E(1),D(1)],[E(2),D(2)],[E(3),D(3)],'color','r','LineWidth',2)

    [~,ry2,~]= rotations(pi/2);
    Aux3= [0;0;-7.5];
    Aux4= [0;0;7.5];
    
    Aux3= rz1*rx1*rz2*ry1*ry2*Aux3;
    Aux4= rz1*rx1*rz2*ry1*ry2*Aux4;

    F= E+Aux3;
    G= E+Aux4;
    cylinderplot (theta,F,G,r,rz1*rx1*rz2*ry1*ry2,'m'); % Calling sub-function cylinderplot to create cylinder %
    
    [~,ry3,~]= rotations(-pi/2);
    [~,~,rz3]= rotations(-th3);
    H= rz1*rx1*rz2*ry1*ry2*rz3*ry3*O;
    I= rz1*rx1*rz2*ry1*ry2*rz3*ry3*[0;0;20];
    H= E+H;
    I= E+I;
    plot3([H(1),I(1)],[H(2),I(2)],[H(3),I(3)],'color','m','LineWidth',2);

    % Generation of fourth revolute joint & links- Green colored %

    Aux5= [0;0;35];
    Aux5= rz1*rx1*rz2*ry1*ry2*rz3*ry3*Aux5;
    J= E+Aux5;
    cylinderplot (theta,I,J,r,rz1*rx1*rz2*ry1*ry2*rz3*ry3,'g'); % Calling sub-function cylinderplot to create cylinder %

    [~,~,rz4]= rotations(th4);
    Aux6= [0;0;20];
    Aux6= rz1*rx1*rz2*ry1*ry2*rz3*ry3*rz4*Aux6;
    K= J+Aux6;
    plot3([J(1),K(1)],[J(2),K(2)],[J(3),K(3)],'color','g','LineWidth',2);

    
    % Generation of fifth revolute joint & links- Orange colored %

    [~,ry4,~]= rotations(pi/2);
    Aux7= [0;0;-7.5];
    Aux8= [0;0;7.5];

    Aux7= rz1*rx1*rz2*ry1*ry2*rz3*ry3*rz4*ry4*Aux7;
    Aux8= rz1*rx1*rz2*ry1*ry2*rz3*ry3*rz4*ry4*Aux8;

    L= K+Aux7;
    M= K+Aux8;  
    cylinderplot (theta,L,M,r,rz1*rx1*rz2*ry1*ry2*rz3*ry3*rz4*ry4,[0.93,0.69,0.13]); % Calling sub-function cylinderplot to create cylinder %

    [~,ry5,~]= rotations(-pi/2);
    [~,~,rz5]= rotations(th5);

    N= rz1*rx1*rz2*ry1*ry2*rz3*ry3*rz4*ry4*rz5*ry5*O;
    P= rz1*rx1*rz2*ry1*ry2*rz3*ry3*rz4*ry4*rz5*ry5*[0;0;20];
    N= N+K;
    P= P+K;
    plot3([N(1),P(1)],[N(2),P(2)],[N(3),P(3)],'color',[0.93,0.69,0.13],'LineWidth',2);

    % Generation of sixth revolute joint & end-effector- Cyan colored %

    Aux9= [0;0;15];
    Aux9= rz1*rx1*rz2*ry1*ry2*rz3*ry3*rz4*ry4*rz5*ry5*Aux9;

    L= P+Aux9;
    cylinderplot (theta,P,L,r,rz1*rx1*rz2*ry1*ry2*rz3*ry3*rz4*ry4*rz5*ry5,'c'); % Calling sub-function cylinderplot to create cylinder %

    [~,~,rz6]= rotations(th6);
    Aux10= [0;0;20];
    Aux10= rz1*rx1*rz2*ry1*ry2*rz3*ry3*rz4*ry4*rz5*ry5*rz6*Aux10;
    M= L+Aux10;
    plot3([M(1),L(1)],[M(2),L(2)],[M(3),L(3)],'color','c','LineWidth',2);
    scatter3(M(1),M(2),M(3),'MarkerEdgeColor','k','MarkerFaceColor','m','Linewidth',1);

    %% SUB-FUNCTION(S)%%

%%
    function [rx,ry,rz]= rotations(th)
    %% A SUB-FUNCTION "rotations" TO APPLY ROTATIONS/LINK TWIST TO ROBOT %% 
    % INPUT(S)  : th: Rotation angle
    % OUTPUT(S) : rx,ry,rz: The x,y,z rotations matrices
    %%
        rx= [1 0 0; 0 cos(th) -sin(th);0 sin(th) cos(th)];
        ry= [cos(th) 0 sin(th);0 1 0;-sin(th) 0 cos(th)];
        rz= [cos(th) -sin(th) 0;sin(th) cos(th) 0; 0 0 1];
    end
%%  
    function cylinderplot (theta,P1,P2,r,Rot,couleur)
    %% A SUB-FUNCTION "cylinderplot" TO CREATE REVOLUTE JOINT(S) %% 
    % INPUT(S)  : theta: For creation of top & bottom circle of revolute
    %             P1,P2: Coordinates of top & bottom of revolute
    %             r: Radius of the cylinder/revolute
    %             Rot: Rotation angles to the joint from robot architecture
    %             couleur: A string which defines the color of the joint
    % OUTPUT(S) : NIL
    %%
        x1= r.*cos(theta);y1= r.*sin(theta);
        z1= zeros(1, length(x1));
        BE(1,:)= x1;BE(2,:)= y1;BE(3,:)= z1;
        BE= Rot*BE;
        Bott(1,:) = BE(1,:) + P1(1);
        Bott(2,:) = BE(2,:) + P1(2);
        Bott(3,:) = BE(3,:) + P1(3);
        Top(1,:) = BE(1,:) + P2(1);
        Top(2,:) = BE(2,:) + P2(2);
        Top(3,:) = BE(3,:) + P2(3);
    
        for j= 1:length(Bott)
            plot3([Bott(1,j),Top(1,j)],[Bott(2,j),Top(2,j)],[Bott(3,j),Top(3,j)],'color',couleur,'LineWidth',2);
        end
    
        fill3(Bott(1,:),Bott(2,:),Bott(3,:),couleur);
        fill3(Top(1,:),Top(2,:),Top(3,:),couleur);
    
    end

end