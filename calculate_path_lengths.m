rootDir = fileparts(mfilename('fullpath'));
simulationFolders = dir(fullfile(rootDir, 'sim_*'));
simulationFolders = simulationFolders([simulationFolders.isdir]);

folderNames = {};
pathLengths = [];

for i = 1:numel(simulationFolders)
    folderPath = fullfile(rootDir, simulationFolders(i).name);
    csvPath = fullfile(folderPath, 'path.csv');

    if ~isfile(csvPath)
        continue;
    end

    pathData = readtable(csvPath);
    variableNames = pathData.Properties.VariableNames;
    xColumn = find(strcmpi(variableNames, 'x'), 1);
    yColumn = find(strcmpi(variableNames, 'y'), 1);

    if isempty(xColumn) || isempty(yColumn)
        error('Expected x and y columns in %s.', csvPath);
    end

    x = pathData{:, xColumn};
    y = pathData{:, yColumn};

    if ~isnumeric(x) || ~isnumeric(y)
        error('The x and y columns must be numeric in %s.', csvPath);
    end

    pathLength = sum(hypot(diff(x), diff(y)));
    folderNames{end + 1, 1} = simulationFolders(i).name;
    pathLengths(end + 1, 1) = pathLength;

    fprintf('%s: %.3f m\n', simulationFolders(i).name, pathLength);
end

if isempty(pathLengths)
    error('No path.csv files found in folders beginning with sim_ under %s.', rootDir);
end

pathLengthResults = table(folderNames, pathLengths, ...
    'VariableNames', {'Simulation', 'PathLength_m'});
disp(pathLengthResults);
