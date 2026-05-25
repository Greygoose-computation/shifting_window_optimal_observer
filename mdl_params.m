%% vehicle params
car.m   = 1800;
car.Jz  = 3100;
car.f   = 1.2;
car.b   = 1.6;
car.C12 = 180000;
car.C34 = 170000;
car.meu = 1;

car.g = 9.81;
car.L = car.f + car.b;

car.Fzf = car.m * car.g * car.b / car.L;
car.Fzr = car.m * car.g * car.f / car.L;

%% horizon params
est.N = 100; %% Number of horizon