"""Strict recognition of RViz's read-only anonymous TF listener."""
import re

def readonly_tf_listener(name,report,rviz_present):
 if not rviz_present or not re.fullmatch(r'/transform_listener_impl_[0-9a-fA-F]+',name):return False
 lines=report.strip().splitlines()
 if not lines or lines[0].strip()!=name:return False
 sections={};section=None
 expected={'Subscribers','Publishers','Service Servers','Service Clients','Action Servers','Action Clients'}
 for line in lines[1:]:
  text=line.strip()
  if not text:continue
  if text.endswith(':') and text[:-1] in expected:section=text[:-1];sections[section]=[]
  elif section and ':' in text:sections[section].append(text.split(':',1)[0])
  else:return False
 if set(sections)!=expected:return False
 return (set(sections['Subscribers'])>={'/tf','/tf_static'} and
         set(sections['Subscribers'])<={'/tf','/tf_static','/parameter_events','/clock'} and
         set(sections['Publishers'])<={'/rosout','/parameter_events'} and
         all(not sections[k] for k in expected-{'Subscribers','Publishers'}))
