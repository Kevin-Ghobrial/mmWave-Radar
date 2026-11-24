function root = spideySetupEnvironment()
%SPIDEYSETUPENVIRONMENT Add study paths and contain generated build caches.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'scripts'),fullfile(root,'scenarios'),fullfile(root,'tests'));
cacheDir=fullfile(root,'results','cache'); codeDir=fullfile(root,'results','codegen');
if ~isfolder(cacheDir), mkdir(cacheDir); end
if ~isfolder(codeDir), mkdir(codeDir); end
Simulink.fileGenControl('set','CacheFolder',cacheDir,'CodeGenFolder',codeDir, ...
    'createDir',true);
end
