%% Algoritmo Genetico para Clase: Ruta Mas Corta (TSP 2D)
% Objetivo: Encontrar el orden de visita de N puntos que minimice
% la distancia total recorrida (regresando al punto inicial).

clc; clear; close all;
rng(7); % Semilla fija para reproducibilidad en clase

%% 1. Parametros del Problema y del Algoritmo Genetico
nCiudades  = 18;     % Numero de puntos / nodos a visitar
tamArea    = 100;    % Espacio 2D de [0, tamArea] x [0, tamArea]
tamPob     = 80;     % Tamano de la poblacion (debe ser par)
maxGen     = 150;    % Numero de generaciones
pc         = 0.85;   % Probabilidad de cruza
pm         = 0.25;   % Probabilidad de mutacion por individuo
nElite     = 2;      % Mejores rutas conservadas intactas

%% 2. Generacion de Coordenadas de los Puntos
cities = tamArea * rand(nCiudades, 2);

% Matriz de distancias euclidianas entre pares de puntos
distMatrix = zeros(nCiudades, nCiudades);
for i = 1:nCiudades
    for j = 1:nCiudades
        distMatrix(i, j) = norm(cities(i, :) - cities(j, :));
    end
end

% Funcion de costo: distancia total del tour cerrado
routeCost = @(route) calcTourDistance(route, distMatrix);

%% 3. Inicializacion de Poblacion (Permutaciones Aleatorias)
pop = zeros(tamPob, nCiudades);
fitness = zeros(tamPob, 1);
for k = 1:tamPob
    pop(k, :) = randperm(nCiudades);
    fitness(k) = routeCost(pop(k, :));
end

bestHistory = zeros(maxGen, 1);
meanHistory = zeros(maxGen, 1);

%% 4. Configuracion de la Figura
fig = figure('Name', 'AG en Clase - Ruta Mas Corta (TSP)', ...
             'Position', [100, 100, 1150, 480]);

%% 5. Ciclo Evolutivo
for gen = 1:maxGen
    [bestDist, bestIdx] = min(fitness);
    bestRoute = pop(bestIdx, :);
    bestHistory(gen) = bestDist;
    meanHistory(gen) = mean(fitness);

    clf(fig);

    % Subplot 1: Mejor ruta actual en el plano 2D
    subplot(1, 2, 1);
    tourCoords = cities([bestRoute, bestRoute(1)], :);
    plot(tourCoords(:,1), tourCoords(:,2), '-o', ...
         'LineWidth', 1.6, 'MarkerSize', 7, ...
         'MarkerFaceColor', [0.1 0.5 0.9], 'Color', [0.1 0.5 0.9]);
    hold on;
    % Marcar punto de partida
    plot(cities(bestRoute(1), 1), cities(bestRoute(1), 2), 'gs', ...
         'MarkerSize', 11, 'MarkerFaceColor', 'g');
    for idx = 1:nCiudades
        text(cities(idx,1) + 1.5, cities(idx,2) + 1.5, num2str(idx), ...
             'FontSize', 9, 'FontWeight', 'bold');
    end
    xlim([0, tamArea]); ylim([0, tamArea]);
    axis square; grid on;
    xlabel('Coordenada X'); ylabel('Coordenada Y');
    title(sprintf('Gen %d/%d | Distancia total = %.2f', ...
                  gen, maxGen, bestDist));
    hold off;

    % Subplot 2: Evolucion de la distancia
    subplot(1, 2, 2);
    plot(1:gen, bestHistory(1:gen), '-', 'LineWidth', 1.8, ...
         'DisplayName', 'Mejor distancia');
    hold on;
    plot(1:gen, meanHistory(1:gen), '--', 'LineWidth', 1.3, ...
         'DisplayName', 'Distancia promedio');
    xlim([1, maxGen]);
    xlabel('Generacion');
    ylabel('Distancia total');
    title('Convergencia del Recorrido');
    grid on;
    legend('Location', 'northeast');
    hold off;

    drawnow limitrate;
    pause(0.03);

    % --- Elitismo ---
    [~, orderIdx] = sort(fitness, 'ascend');
    elitePop = pop(orderIdx(1:nElite), :);

    % --- Seleccion por Ruleta ---
    % Como se minimiza la distancia, la aptitud es 1/distancia:
    % rutas mas cortas obtienen una rebanada mas grande de la ruleta.
    aptitud  = 1 ./ fitness;
    probAcum = cumsum(aptitud) / sum(aptitud);
    matingPool = zeros(tamPob - nElite, nCiudades);
    for i = 1:(tamPob - nElite)
        r = rand;
        sel = find(probAcum >= r, 1, 'first');
        matingPool(i, :) = pop(sel, :);
    end

    % --- Cruza por Orden (Order Crossover - OX) ---
    offspring = zeros(size(matingPool));
    for i = 1:2:(size(matingPool, 1) - 1)
        p1 = matingPool(i, :);
        p2 = matingPool(i+1, :);
        if rand < pc
            offspring(i, :)   = orderCrossover(p1, p2);
            offspring(i+1, :) = orderCrossover(p2, p1);
        else
            offspring(i, :)   = p1;
            offspring(i+1, :) = p2;
        end
    end
    if mod(size(matingPool, 1), 2) == 1
        offspring(end, :) = matingPool(end, :);
    end

    % --- Mutacion por Inversion de Sub-ruta ---
    for i = 1:size(offspring, 1)
        if rand < pm
            idxPair = sort(randperm(nCiudades, 2));
            a = idxPair(1); b = idxPair(2);
            offspring(i, a:b) = fliplr(offspring(i, a:b));
        end
    end

    % --- Nueva Poblacion y Evaluacion ---
    pop = [elitePop; offspring];
    for k = 1:tamPob
        fitness(k) = routeCost(pop(k, :));
    end
end

%% 6. Resumen Final
[finalBest, finalIdx] = min(fitness);
fprintf('\n=== RESUMEN FINAL TSP ===\n');
fprintf('Menor distancia encontrada: %.4f\n', finalBest);
fprintf('Orden de visita: ');
fprintf('%d -> ', pop(finalIdx, :));
fprintf('%d\n', pop(finalIdx, 1));

%% --- Funciones Auxiliares ---
function totalDist = calcTourDistance(route, distMatrix)
    n = length(route);
    totalDist = 0;
    for k = 1:(n - 1)
        totalDist = totalDist + distMatrix(route(k), route(k+1));
    end
    totalDist = totalDist + distMatrix(route(n), route(1));
end

function child = orderCrossover(p1, p2)
    n = length(p1);
    cut = sort(randperm(n, 2));
    c1 = cut(1); c2 = cut(2);

    child = zeros(1, n);
    child(c1:c2) = p1(c1:c2);

    % Rellenar con elementos de p2 en orden sin duplicados
    p2Filtered = p2(~ismember(p2, child(c1:c2)));
    pos = 1;
    for idx = 1:n
        if idx < c1 || idx > c2
            child(idx) = p2Filtered(pos);
            pos = pos + 1;
        end
    end
end
