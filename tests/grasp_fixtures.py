"""Real Robonix lifecycle/Executor/MCP/VLM pipeline, local fake hardware only."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import socket
import sys
import uuid

import numpy as np
import yaml

ROOT=Path(__file__).resolve().parents[1]
for directory in ('tests','scripts','primitives/nova2_arm','primitives/tg9801_gripper/tests',
                  'primitives/orbbec_camera','primitives/orbbec_camera/tests',
                  'skills/pick/rbnx-build/codegen/proto_gen'):
    sys.path.insert(0,str(ROOT/directory))
from fake_robot import FakeRobot
from fake_gripper import FakeGripper
from orbbec_usb.controller import camera_key
from fake_worker import metadata
import grpc
import pilot_pb2
import robonix_contracts_pb2_grpc


def port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0));return sock.getsockname()[1]


class ModelCamera(BaseHTTPRequestHandler):
    vision_calls=0
    agent_calls=0
    agent_cap='pick.pick_status'
    agent_args={'operation_id':''}

    def log_message(self,*args):pass

    def do_GET(self):
        if self.path.startswith('/api/'):
            self.send_response(500);self.end_headers()  # No HTTP camera fallback may be used.
        else:
            self.send_response(200);self.end_headers();self.wfile.write(b'{"data":[{"id":"local-test-model"}]}')

    def vision_result(self, request):
        return dict(found=True,label='green block',confidence=.95,
            bbox_xyxy=[200,200,400,300],top_corners_px=[[200,200],[400,200],[400,300],[200,300]])

    def do_POST(self):
        request=json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        vision=any(isinstance(m.get('content'),list) and any(p.get('type')=='image_url' for p in m['content']) for m in request['messages'])
        if vision:
            type(self).vision_calls+=1
            content=json.dumps(self.vision_result(request))
        else:
            type(self).agent_calls+=1;done=type(self).agent_calls>1
            content=json.dumps({'content':'MOCK_GRASP_CHAT_DONE' if done else 'Use the requested Nova2 grasp skill.',
                'rtdl_description':'Nova2 grasp smoke',
                'rtdl':{'op':'sequence','op_id':2,'description':'done','children':[]} if done else
                    {'op':'do','op_id':1,'description':'Call Nova2 grasp skill','cap':self.agent_cap,'args':self.agent_args},
                'task_update':{'goal':'Test grasp skill','success_criterion':'Skill tool accepted',
                    'status':'done' if done else 'in_progress'}})
        self.send_response(200)
        if request.get('stream'):
            self.send_header('Content-Type','text/event-stream');self.end_headers()
            for delta,finish in [({'role':'assistant','content':content},None),({},'stop')]:
                chunk={'id':'local','object':'chat.completion.chunk','model':'local-test-model',
                    'choices':[{'index':0,'delta':delta,'finish_reason':finish}]}
                self.wfile.write(('data: '+json.dumps(chunk)+'\n\n').encode())
            self.wfile.write(b'data: [DONE]\n\n')
        else:
            self.send_header('Content-Type','application/json');self.end_headers()
            self.wfile.write(json.dumps({'choices':[{'message':{'content':content}}]}).encode())


def arm_call(name,args,executor):
    ident=uuid.uuid4().hex
    leaf=pilot_pb2.RtdlNode(node_kind=2,op_id=name,description='Fake arm '+name,call=pilot_pb2.CapabilityCall(call_id=ident,
        provider_id='nova2_arm',contract_id='robonix/primitive/dobot_nova2/'+name,args_json=json.dumps(args)))
    plan=pilot_pb2.Plan(plan_id=ident,session_id=ident,round=1,root_index=0,nodes=[leaf])
    with grpc.insecure_channel(executor) as channel:
        for e in robonix_contracts_pb2_grpc.RobonixSystemExecutorExecuteStub(channel).Execute(plan,timeout=15):
            r=e.node_state.leaf_result
            if e.event_kind==1 and r.call_id==ident:
                assert r.success,(r.error,r.output)
                response=json.loads(r.output);assert response['ok'],response
                return json.loads(response['result_json'])
    raise RuntimeError('No arm result')
