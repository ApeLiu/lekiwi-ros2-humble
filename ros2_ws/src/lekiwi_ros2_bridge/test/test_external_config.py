"""Configuration placement must not relocate the runtime's executable source."""
import ast
import json
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest

from lekiwi_ros2_bridge import tasks


@pytest.fixture
def project(tmp_path):
    root=tmp_path/'project with spaces';ws=root/'ros2_ws'
    (ws/'runtime').mkdir(parents=True)
    for name in ('start_host.py','task_runner.py'):
        (ws/'runtime'/name).write_text('# harmless test runtime marker\n')
    package=ws/'src/lekiwi_ros2_bridge'
    (package/'launch').mkdir(parents=True)
    (package/'lekiwi_ros2_bridge').mkdir()
    launch=package/'launch/real.launch.py';launch.touch()
    task_file=package/'lekiwi_ros2_bridge/tasks.py';task_file.touch()
    model=tmp_path/'checkpoint';model.mkdir()
    external=tmp_path/'external profiles';external.mkdir()
    config=external/'experiment.json'
    config.write_text(json.dumps({'task_python':sys.executable,'policy_path':str(model)}))
    return SimpleNamespace(root=root,ws=ws,launch=launch,task_file=task_file,config=config)


def actual_launch_setup(file):
    path=Path(__file__).parents[1]/'launch/real.launch.py'
    source=ast.parse(path.read_text())
    functions=[n for n in source.body if isinstance(n,ast.FunctionDef) and n.name=='_launch_setup']
    class LaunchConfiguration:
        def __init__(self,name):self.name=name
        def perform(self,context):return context[self.name]
    class Entity:
        def __init__(self,*args,**kwargs):self.options=kwargs
    namespace={'Path':Path,'json':json,'LaunchConfiguration':LaunchConfiguration,
               'ExecuteProcess':Entity,'Node':Entity,'RegisterEventHandler':Entity,'OnProcessExit':Entity,
               'EmitEvent':Entity,'Shutdown':Entity,'ParameterValue':lambda value,**kw:value,
               '__file__':str(file)}
    # Keep the real path resolver when present; only ROS launch entities are inert.
    try:
        from lekiwi_ros2_bridge.runtime_paths import runtime_workspace
    except ImportError:
        pass
    else:
        namespace['runtime_workspace']=runtime_workspace
    exec(compile(ast.Module(body=functions,type_ignores=[]),str(path),'exec'),namespace)
    return namespace['_launch_setup']


def test_external_config_launches_project_host_and_uses_project_task_defaults(project):
    entities=actual_launch_setup(project.launch)({'config':str(project.config)})
    host,bridge=entities[:2]
    assert host.options['cmd']==[sys.executable,str(project.ws/'runtime/start_host.py'),
                                '--config',str(project.config)]
    params=bridge.options['parameters'][0]
    assert params['task_config']==str(project.config)
    assert params['task_runner']==str(project.ws/'runtime/task_runner.py')
    assert params['task_log_dir']==str(project.root/'logs/tasks')


@pytest.mark.parametrize('explicit_runner',[False,True])
def test_task_manager_defaults_follow_source_workspace_not_external_profile(project,monkeypatch,explicit_runner):
    monkeypatch.setattr(tasks,'__file__',str(project.task_file))
    if explicit_runner:
        custom=project.root/'custom runner.py';custom.write_text('# marker\n')
        cfg=json.loads(project.config.read_text());cfg['task_runner']=str(custom)
        project.config.write_text(json.dumps(cfg))
    captured=[]
    def spawn(args,**kwargs):
        captured.append((args,kwargs))
        return SimpleNamespace(pid=0,poll=lambda:0,wait=lambda:0,returncode=0)
    monkeypatch.setattr(tasks.subprocess,'Popen',spawn)
    manager=tasks.TaskManager('','',str(project.config),'')
    try:
        manager.start('policy')
        args,options=captured[0]
        assert args[2]==str(custom if explicit_runner else project.ws/'runtime/task_runner.py')
        assert args[args.index('--config')+1]==str(project.config)
        assert options['cwd']==str(project.ws)
        assert manager.log_path.parent==project.root/'logs/tasks'
    finally:
        manager.close()


@pytest.mark.parametrize("layout", ["installed", "symlink"])
def test_runtime_workspace_survives_installation_and_checkout_symlink(project,tmp_path,layout):
    from lekiwi_ros2_bridge.runtime_paths import runtime_workspace
    if layout=="installed":
        source=project.ws/'install/lekiwi_ros2_bridge/lib/python3.10/site-packages/lekiwi_ros2_bridge/tasks.py'
        source.parent.mkdir(parents=True);source.touch()
    else:
        alias=tmp_path/'project alias';alias.symlink_to(project.root,target_is_directory=True)
        source=alias/'ros2_ws/src/lekiwi_ros2_bridge/lekiwi_ros2_bridge/tasks.py'
    assert runtime_workspace(source)==project.ws


def test_explicit_standalone_runner_does_not_require_checkout_runtime(project,tmp_path,monkeypatch):
    missing_source=tmp_path/'standalone install/tasks.py'
    missing_source.parent.mkdir();missing_source.touch()
    monkeypatch.setattr(tasks,'__file__',str(missing_source))
    runner=tmp_path/'custom standalone/runner.py';runner.parent.mkdir();runner.write_text('# marker\n')
    captured=[]
    def spawn(args,**kwargs):
        captured.append((args,kwargs))
        return SimpleNamespace(pid=0,poll=lambda:0,wait=lambda:0,returncode=0)
    monkeypatch.setattr(tasks.subprocess,'Popen',spawn)
    manager=tasks.TaskManager(sys.executable,str(runner),str(project.config),str(tmp_path/'logs'))
    try:
        manager.start('policy')
        assert captured[0][0][2]==str(runner)
        assert captured[0][1]['cwd']==str(runner.parent)
    finally:
        manager.close()
