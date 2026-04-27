function robot_slider_control()

% ===== 1. 加载URDF =====
robot = importrobot('SuArmT.urdf');
robot.DataFormat = 'struct';

config = homeConfiguration(robot);

% ===== 2. 创建窗口 =====
fig = figure('Name','Robot Control','NumberTitle','off');
ax = axes('Parent', fig);

show(robot, config, 'Parent', ax, 'Frames','off');
view(135,20);
axis equal
axis on      % 关闭坐标轴（更干净）
grid on      % 关闭网格
hold on

n = length(config);

% ===== 3. 创建滑块 =====
sliders = gobjects(n,1);

for i = 1:n
    sliders(i) = uicontrol('Style', 'slider', ...
        'Min', -pi, 'Max', pi, ...
        'Value', 0, ...
        'Position', [50 40*i 300 20], ...
        'Callback', @(src, event) updateRobot());
    
    uicontrol('Style','text', ...
        'Position',[360 40*i 60 20], ...
        'String',['J' num2str(i)]);
end

% ===== 4. 更新函数 =====
function updateRobot()
    for i = 1:length(sliders)
        config(i).JointPosition = sliders(i).Value;
    end
    
    show(robot, config, 'Parent', ax, ...
        'PreservePlot', false, ...
        'Frames','off');   % 关闭坐标系
    
    drawnow;
end

end