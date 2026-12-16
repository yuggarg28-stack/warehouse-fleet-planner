import express from 'express';
import cors from 'cors';
import mongoose from 'mongoose';
import { spawn } from 'node:child_process';
import { existsSync, readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import { runPlanner } from './planner.js';
import 'dotenv/config';

const app=express(), port=Number(process.env.PORT||5000), here=path.dirname(fileURLToPath(import.meta.url));
app.use(cors());app.use(express.json({limit:'1mb'}));
let mongoReady=false;
const schema=new mongoose.Schema({createdAt:{type:Date,default:Date.now},algorithm:String,success:Boolean,metrics:Object,scenario:Object,paths:Array});
const Run=mongoose.model('PlanningRun',schema);
const file=path.resolve(here,'../data/runs.json');mkdirSync(path.dirname(file),{recursive:true});
function readRuns(){try{return JSON.parse(readFileSync(file,'utf8'));}catch{return [];}}
async function saveRun(run){if(mongoReady){const doc=await Run.create(run);return {_id:String(doc._id),...run};}const all=readRuns();const saved={_id:`local-${Date.now()}`, ...run};all.unshift(saved);writeFileSync(file,JSON.stringify(all.slice(0,50),null,2));return saved;}
function validate(body){if(!body||!Number.isInteger(body.width)||!Number.isInteger(body.height)||body.width<4||body.height<4||body.width>40||body.height>30)throw Error('Map size must be 4×4 to 40×30.');if(!Array.isArray(body.grid)||body.grid.length!==body.height||body.grid.some(r=>typeof r!=='string'||r.length!==body.width||/[^.#]/.test(r)))throw Error('Grid must match the map size and contain only . and # cells.');if(!Array.isArray(body.agents)||body.agents.length<1||body.agents.length>12)throw Error('Add between 1 and 12 robots.');if(!['astar','prioritized','cbs','ecbs'].includes(body.algorithm||'cbs'))throw Error('Choose A*, prioritized planning, CBS, or ECBS.');const ids=new Set(),starts=new Set(),goals=new Set();for(const a of body.agents){if(!Number.isInteger(a.id)||ids.has(a.id))throw Error('Robot IDs must be unique integers.');ids.add(a.id);for(const [label,p] of [['start',a.start],['goal',a.goal]])if(!Array.isArray(p)||p.length!==2||!Number.isInteger(p[0])||!Number.isInteger(p[1])||p[0]<0||p[1]<0||p[0]>=body.width||p[1]>=body.height||body.grid[p[1]][p[0]]==='#')throw Error(`Robot ${label} must be on an open map cell.`);const sk=a.start.join(','),gk=a.goal.join(',');if(starts.has(sk))throw Error('Two robots cannot share a starting cell.');if(goals.has(gk))throw Error('Each robot needs a unique goal cell.');starts.add(sk);goals.add(gk);}return body;}
function cppAvailable(){const candidates=[path.resolve(here,'../../planner-cpp/build/warehouse_planner.exe'),path.resolve(here,'../../planner-cpp/build/Release/warehouse_planner.exe'),path.resolve(here,'../../planner-cpp/build/warehouse_planner')];return candidates.find(existsSync)||null;}
function runCpp(bin,input){return new Promise((resolve,reject)=>{const p=spawn(bin,[],{windowsHide:true});let out='',err='';p.stdout.on('data',d=>out+=d);p.stderr.on('data',d=>err+=d);p.on('error',reject);p.on('close',code=>{if(code!==0)return reject(Error(err||`Planner exited ${code}`));try{resolve(JSON.parse(out));}catch{reject(Error('Planner returned invalid JSON.'));}});p.stdin.end(JSON.stringify(input));});}
app.get('/api/health',(_,res)=>res.json({ok:true,database:mongoReady?'MongoDB':'local JSON',cpp:!!cppAvailable()}));
app.get('/api/scenario',(_,res)=>res.json({width:14,height:10,grid:['##############','#............#','#..##........#','#............#','#......#.....#','#......#.....#','#............#','#........##..#','#............#','##############'],agents:[{id:1,start:[1,1],goal:[12,8]},{id:2,start:[12,1],goal:[1,8]},{id:3,start:[1,8],goal:[12,1]}]}));
app.post('/api/plan',async(req,res)=>{try{const input=validate(req.body);let result;try{result=cppAvailable()?await runCpp(cppAvailable(),input):runPlanner(input);}catch{result=runPlanner(input);}const run=await saveRun({createdAt:new Date(),algorithm:result.algorithm,success:result.success,metrics:result.metrics,scenario:input,paths:result.paths});res.json({...result,runId:run._id,storage:mongoReady?'MongoDB':'local JSON'});}catch(e){res.status(400).json({error:e.message||'Planning failed.'});}});
app.get('/api/runs',async(_,res)=>{try{const runs=mongoReady?await Run.find().sort({createdAt:-1}).limit(25).lean():readRuns().slice(0,25);res.json(runs.map(r=>({...r,_id:String(r._id)})));}catch(e){res.status(500).json({error:e.message});}});
app.get('/api/runs/:id',async(req,res)=>{try{const r=mongoReady?await Run.findById(req.params.id).lean():readRuns().find(x=>x._id===req.params.id);if(!r)return res.status(404).json({error:'Run not found.'});res.json(r);}catch(e){res.status(400).json({error:'Invalid run id.'});}});
app.delete('/api/runs',async(_,res)=>{try{if(mongoReady)await Run.deleteMany({});else writeFileSync(file,'[]');res.json({ok:true});}catch(e){res.status(500).json({error:e.message});}});
const frontendDist=path.resolve(here,'../../frontend/dist');
if(existsSync(frontendDist)){app.use(express.static(frontendDist));app.get('*',(_,res)=>res.sendFile(path.join(frontendDist,'index.html')));}
app.use((err,_,res,__)=>(res.status(500).json({error:err.message||'Unexpected server error.'})));
app.listen(port,()=>console.log(`Fleet planner API listening on http://localhost:${port}`));
if(process.env.MONGODB_URI)mongoose.connect(process.env.MONGODB_URI).then(()=>{mongoReady=true;console.log('MongoDB connected');}).catch(e=>console.log(`MongoDB unavailable; using local JSON history (${e.message})`));
